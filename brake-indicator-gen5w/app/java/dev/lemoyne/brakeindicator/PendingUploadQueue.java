package dev.lemoyne.brakeindicator;

import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.Date;
import java.util.Deque;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Set;

/**
 * Bounded queue for compressed {@code .tar.gz} drive logs, supporting both pure in-RAM operation
 * (for unit tests) and optional atomic app-private disk spooling ({@code <filesDir>/pending-uploads/})
 * so drives completed away from Home Wi-Fi survive head-unit power-offs with zero 20 Hz flash wear
 * (at most one sequential ~250-350 KB write per completed drive) and automatically upload when
 * Home Wi-Fi connects.
 */
public final class PendingUploadQueue {

    public static final int DEFAULT_MAX_ITEMS = 4;
    public static final int DEFAULT_MAX_TOTAL_BYTES = 2 * 1024 * 1024; // 2 MB in-RAM default

    public static final int DISK_DEFAULT_MAX_ITEMS = 24;
    public static final int DISK_DEFAULT_MAX_TOTAL_BYTES = 8 * 1024 * 1024; // 8 MB disk spool ceiling (~24 drives)

    public static final class QueuedDrive {
        public final String stamp;
        public final String dateFolder;
        public final String archiveFileName;
        public final byte[] tarGzBytes;
        public final AutoExportCoordinator.Trigger trigger;
        public final int exportedRows;
        public final String commitMessage;
        public final long createdWallMs;
        public int attemptCount;
        public String lastError;
        String spoolStem;

        public QueuedDrive(
                String stamp,
                String dateFolder,
                String archiveFileName,
                byte[] tarGzBytes,
                AutoExportCoordinator.Trigger trigger,
                int exportedRows,
                String commitMessage,
                long createdWallMs) {
            this.stamp = stamp == null ? "" : stamp;
            this.dateFolder = dateFolder == null ? "" : dateFolder;
            this.archiveFileName = archiveFileName == null ? "brake-drive.tar.gz" : archiveFileName;
            this.tarGzBytes = tarGzBytes == null ? new byte[0] : tarGzBytes;
            this.trigger = trigger == null ? AutoExportCoordinator.Trigger.MANUAL : trigger;
            this.exportedRows = exportedRows;
            this.commitMessage = commitMessage == null ? "telemetry log" : commitMessage;
            this.createdWallMs = createdWallMs;
        }
    }

    private final File spoolDir;
    private final int maxItems;
    private final int maxTotalBytes;
    private final Deque<QueuedDrive> queue = new ArrayDeque<QueuedDrive>();
    private int totalBytes;
    private long nextSpoolSeq = 1L;

    public PendingUploadQueue() {
        this(null, DEFAULT_MAX_ITEMS, DEFAULT_MAX_TOTAL_BYTES);
    }

    public PendingUploadQueue(int maxItems, int maxTotalBytes) {
        this(null, maxItems, maxTotalBytes);
    }

    public PendingUploadQueue(File spoolDir) {
        this(spoolDir, DISK_DEFAULT_MAX_ITEMS, DISK_DEFAULT_MAX_TOTAL_BYTES);
    }

    public PendingUploadQueue(File spoolDir, int maxItems, int maxTotalBytes) {
        this.spoolDir = spoolDir;
        this.maxItems = Math.max(1, maxItems);
        this.maxTotalBytes = Math.max(65536, maxTotalBytes);
        if (this.spoolDir != null) {
            loadFromDiskLocked();
        }
    }

    public boolean isDiskBacked() {
        return spoolDir != null;
    }

    public static QueuedDrive packageDrive(
            TelemetryRecorder.ExportPayload payload,
            TelemetryRecorder.ScoreSnapshot score,
            AutoExportCoordinator.Trigger trigger,
            long wallTimeMs) throws IOException {
        long ts = wallTimeMs > 0L ? wallTimeMs : System.currentTimeMillis();
        Date d = new Date(ts);
        String stamp = new SimpleDateFormat("yyyyMMdd-HHmmss", Locale.US).format(d);
        String dateFolder = new SimpleDateFormat("yyyy-MM-dd", Locale.US).format(d);
        AutoExportCoordinator.Trigger trig = trigger == null ? AutoExportCoordinator.Trigger.MANUAL : trigger;

        String slug;
        if (trig == AutoExportCoordinator.Trigger.SHIFT_TO_PARK) {
            slug = "park";
        } else if (trig == AutoExportCoordinator.Trigger.BUFFER_NEAR_FULL) {
            slug = "buffer95";
        } else {
            slug = "manual";
        }

        byte[] gz = TarGzArchive.buildDatasetArchive(stamp, payload.csv, payload.summary, ts);
        String archiveName = "brake-drive-" + stamp + "-" + slug + ".tar.gz";
        int kb = Math.max(1, (gz.length + 512) / 1024);

        String scorePart;
        if (score != null && score.scoredSamples > 0L) {
            scorePart = String.format(
                    Locale.US,
                    "OBD=%d samples, agree=%.1f%%",
                    Long.valueOf(score.scoredSamples),
                    Float.valueOf(score.agreementPct()));
        } else {
            scorePart = "OBD=standby";
        }

        String modelPart = (payload != null
                && payload.activeModelTag != null
                && !payload.activeModelTag.isEmpty())
                ? (", model=" + payload.activeModelTag)
                : "";

        String commitMsg = String.format(
                Locale.US,
                "drive(%s): %,d rows%s, %s (%d KB gz)",
                slug,
                Integer.valueOf(payload.exportedRows),
                modelPart,
                scorePart,
                Integer.valueOf(kb));

        return new QueuedDrive(
                stamp,
                dateFolder,
                archiveName,
                gz,
                trig,
                payload.exportedRows,
                commitMsg,
                ts);
    }

    public static final String PROBE_ARCHIVE_PREFIX = "obd-uds-probe-";

    public static boolean isProbeArchive(QueuedDrive drive) {
        return drive != null
                && drive.archiveFileName != null
                && drive.archiveFileName.startsWith(PROBE_ARCHIVE_PREFIX);
    }

    public static QueuedDrive packageProbeReport(
            String probeReportText,
            String headline,
            long wallTimeMs) throws IOException {
        long ts = wallTimeMs > 0L ? wallTimeMs : System.currentTimeMillis();
        Date d = new Date(ts);
        String stamp = new SimpleDateFormat("yyyyMMdd-HHmmss", Locale.US).format(d);
        String dateFolder = new SimpleDateFormat("yyyy-MM-dd", Locale.US).format(d);
        byte[] gz = TarGzArchive.buildProbeArchive(stamp, probeReportText, ts);
        String archiveName = PROBE_ARCHIVE_PREFIX + stamp + ".tar.gz";
        int kb = Math.max(1, (gz.length + 512) / 1024);
        String cleanHeadline = (headline == null || headline.trim().isEmpty())
                ? "E-GMP UDS 0x22 diff report"
                : headline.trim();
        String commitMsg = String.format(
                Locale.US,
                "probe(obd-uds): %s (%d KB gz)",
                cleanHeadline,
                Integer.valueOf(kb));
        return new QueuedDrive(
                stamp,
                dateFolder,
                archiveName,
                gz,
                AutoExportCoordinator.Trigger.MANUAL,
                0,
                commitMsg,
                ts);
    }

    public synchronized boolean enqueue(QueuedDrive item) {
        if (item == null || item.tarGzBytes.length > maxTotalBytes) {
            return false;
        }
        while (!queue.isEmpty()
                && (queue.size() >= maxItems || (totalBytes + item.tarGzBytes.length) > maxTotalBytes)) {
            QueuedDrive dropped = queue.removeFirst();
            totalBytes = Math.max(0, totalBytes - dropped.tarGzBytes.length);
            deleteSpoolFilesLocked(dropped.spoolStem);
        }
        if (spoolDir != null) {
            persistItemLocked(item);
        }
        queue.addLast(item);
        totalBytes += item.tarGzBytes.length;
        return true;
    }

    public synchronized QueuedDrive peekOldest() {
        return queue.peekFirst();
    }

    public synchronized boolean remove(QueuedDrive item) {
        if (queue.remove(item)) {
            totalBytes = Math.max(0, totalBytes - item.tarGzBytes.length);
            deleteSpoolFilesLocked(item.spoolStem);
            item.spoolStem = null;
            return true;
        }
        return false;
    }

    public synchronized int size() {
        return queue.size();
    }

    public synchronized int totalBytes() {
        return totalBytes;
    }

    public synchronized boolean isEmpty() {
        return queue.isEmpty();
    }

    public synchronized void clear() {
        for (QueuedDrive d : queue) {
            deleteSpoolFilesLocked(d.spoolStem);
            d.spoolStem = null;
        }
        queue.clear();
        totalBytes = 0;
        if (spoolDir != null && spoolDir.isDirectory()) {
            File[] files = spoolDir.listFiles();
            if (files != null) {
                for (int i = 0; i < files.length; i++) {
                    if (files[i].isFile()) {
                        files[i].delete();
                    }
                }
            }
        }
    }

    public synchronized List<QueuedDrive> snapshotItems() {
        return new ArrayList<QueuedDrive>(queue);
    }

    private void persistItemLocked(QueuedDrive item) {
        if (spoolDir == null) return;
        try {
            if (!spoolDir.exists() && !spoolDir.mkdirs()) {
                return;
            }
            long seq = nextSpoolSeq++;
            String base = sanitizeStem(item.archiveFileName);
            String stem = String.format(
                    Locale.US,
                    "%013d-%06d-%s",
                    Long.valueOf(Math.max(0L, item.createdWallMs)),
                    Long.valueOf(seq),
                    base);

            JSONObject meta = new JSONObject();
            meta.put("stamp", item.stamp);
            meta.put("dateFolder", item.dateFolder);
            meta.put("archiveFileName", item.archiveFileName);
            meta.put("trigger", item.trigger.name());
            meta.put("exportedRows", item.exportedRows);
            meta.put("commitMessage", item.commitMessage);
            meta.put("createdWallMs", item.createdWallMs);

            File gzFile = new File(spoolDir, stem + ".tar.gz");
            File metaFile = new File(spoolDir, stem + ".json");
            if (!writeAtomic(gzFile, item.tarGzBytes)) {
                gzFile.delete();
                return;
            }
            if (!writeAtomic(metaFile, meta.toString().getBytes("UTF-8"))) {
                gzFile.delete();
                metaFile.delete();
                return;
            }
            item.spoolStem = stem;
        } catch (Throwable ignored) {
        }
    }

    private void loadFromDiskLocked() {
        if (spoolDir == null || !spoolDir.isDirectory()) {
            return;
        }
        File[] files = spoolDir.listFiles();
        if (files == null || files.length == 0) {
            return;
        }
        List<File> metaFiles = new ArrayList<File>();
        for (int i = 0; i < files.length; i++) {
            File f = files[i];
            if (!f.isFile()) continue;
            String name = f.getName();
            if (name.endsWith(".tmp")) {
                f.delete();
            } else if (name.endsWith(".json")) {
                metaFiles.add(f);
            }
        }
        File[] sortedMeta = metaFiles.toArray(new File[metaFiles.size()]);
        Arrays.sort(sortedMeta, new Comparator<File>() {
            @Override
            public int compare(File a, File b) {
                return a.getName().compareTo(b.getName());
            }
        });

        Set<String> validGzNames = new HashSet<String>();
        List<QueuedDrive> loaded = new ArrayList<QueuedDrive>(sortedMeta.length);
        for (int i = 0; i < sortedMeta.length; i++) {
            File mf = sortedMeta[i];
            String mName = mf.getName();
            String stem = mName.substring(0, mName.length() - 5);
            updateNextSeqFromStem(stem);
            File gzFile = new File(spoolDir, stem + ".tar.gz");
            if (!gzFile.isFile() || gzFile.length() <= 0L || gzFile.length() > maxTotalBytes) {
                mf.delete();
                gzFile.delete();
                continue;
            }
            try {
                String metaText = new String(readBytes(mf, 32768), "UTF-8");
                JSONObject meta = new JSONObject(metaText);
                byte[] gzBytes = readBytes(gzFile, maxTotalBytes);
                AutoExportCoordinator.Trigger trig = parseTriggerSafe(meta.optString("trigger", "MANUAL"));
                QueuedDrive d = new QueuedDrive(
                        meta.optString("stamp", ""),
                        meta.optString("dateFolder", ""),
                        meta.optString("archiveFileName", stem + ".tar.gz"),
                        gzBytes,
                        trig,
                        meta.optInt("exportedRows", 0),
                        meta.optString("commitMessage", "telemetry log"),
                        meta.optLong("createdWallMs", 0L));
                d.spoolStem = stem;
                loaded.add(d);
                validGzNames.add(gzFile.getName());
            } catch (Throwable corrupt) {
                mf.delete();
                gzFile.delete();
            }
        }

        // Delete any orphan .tar.gz files lacking a valid .json companion
        File[] remaining = spoolDir.listFiles();
        if (remaining != null) {
            for (int i = 0; i < remaining.length; i++) {
                File f = remaining[i];
                if (f.isFile() && f.getName().endsWith(".tar.gz") && !validGzNames.contains(f.getName())) {
                    f.delete();
                }
            }
        }

        // Enqueue in chronological order, enforcing maxItems and maxTotalBytes bounds
        for (int i = 0; i < loaded.size(); i++) {
            QueuedDrive item = loaded.get(i);
            while (!queue.isEmpty()
                    && (queue.size() >= maxItems || (totalBytes + item.tarGzBytes.length) > maxTotalBytes)) {
                QueuedDrive evicted = queue.removeFirst();
                totalBytes = Math.max(0, totalBytes - evicted.tarGzBytes.length);
                deleteSpoolFilesLocked(evicted.spoolStem);
            }
            queue.addLast(item);
            totalBytes += item.tarGzBytes.length;
        }
    }

    private void updateNextSeqFromStem(String stem) {
        if (stem == null) return;
        int firstDash = stem.indexOf('-');
        if (firstDash <= 0) return;
        int secondDash = stem.indexOf('-', firstDash + 1);
        if (secondDash <= firstDash + 1) return;
        try {
            long parsed = Long.parseLong(stem.substring(firstDash + 1, secondDash));
            if (parsed >= nextSpoolSeq) {
                nextSpoolSeq = parsed + 1L;
            }
        } catch (NumberFormatException ignored) {
        }
    }

    private void deleteSpoolFilesLocked(String stem) {
        if (spoolDir == null || stem == null || stem.isEmpty()) {
            return;
        }
        try {
            new File(spoolDir, stem + ".json").delete();
            new File(spoolDir, stem + ".tar.gz").delete();
        } catch (Throwable ignored) {
        }
    }

    private static String sanitizeStem(String archiveName) {
        String s = archiveName == null ? "drive" : archiveName.trim();
        if (s.endsWith(".tar.gz")) {
            s = s.substring(0, s.length() - 7);
        }
        StringBuilder sb = new StringBuilder(s.length());
        for (int i = 0; i < s.length() && sb.length() < 64; i++) {
            char c = s.charAt(i);
            if ((c >= 'a' && c <= 'z')
                    || (c >= 'A' && c <= 'Z')
                    || (c >= '0' && c <= '9')
                    || c == '-' || c == '_') {
                sb.append(c);
            }
        }
        return sb.length() == 0 ? "drive" : sb.toString();
    }

    private static AutoExportCoordinator.Trigger parseTriggerSafe(String raw) {
        if (raw == null) return AutoExportCoordinator.Trigger.MANUAL;
        try {
            return AutoExportCoordinator.Trigger.valueOf(raw.trim());
        } catch (Exception e) {
            return AutoExportCoordinator.Trigger.MANUAL;
        }
    }

    private static boolean writeAtomic(File target, byte[] data) {
        File tmp = new File(target.getParentFile(), "." + target.getName() + ".tmp");
        FileOutputStream fos = null;
        try {
            fos = new FileOutputStream(tmp);
            fos.write(data);
            fos.flush();
            try {
                fos.getFD().sync();
            } catch (Throwable ignored) {}
            fos.close();
            fos = null;
            if (target.exists()) {
                target.delete();
            }
            if (tmp.renameTo(target)) {
                return true;
            }
            tmp.delete();
            return false;
        } catch (Throwable t) {
            if (fos != null) {
                try { fos.close(); } catch (Throwable ignored) {}
            }
            tmp.delete();
            return false;
        }
    }

    private static byte[] readBytes(File f, int maxBytes) throws IOException {
        FileInputStream fis = new FileInputStream(f);
        try {
            ByteArrayOutputStream out = new ByteArrayOutputStream((int) Math.min(maxBytes, Math.max(256L, f.length())));
            byte[] buf = new byte[4096];
            int n;
            while ((n = fis.read(buf)) >= 0) {
                if (out.size() + n > maxBytes) {
                    throw new IOException("Spool file exceeds size cap");
                }
                out.write(buf, 0, n);
            }
            return out.toByteArray();
        } finally {
            fis.close();
        }
    }
}
