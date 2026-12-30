package dev.lemoyne.brakeindicator;

import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Comparator;
import java.util.Date;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.TreeMap;
import java.util.concurrent.atomic.AtomicBoolean;

/**
 * Strictly read-only Hyundai/Kia E-GMP OBD-II UDS ({@code 0x22 ReadDataByIdentifier}) snapshot
 * &amp; byte-diff discovery engine for locating live regen level ({@code L0..L3 / i-Pedal / Auto}),
 * paddle switch state, Auto-Hold, Drive Mode, and Smart Cruise Control (SCC) bytes over ELM327 BLE
 * or loopback TCP bridge.
 *
 * Workflow:
 *  1. {@link #runDiscoveryAndBaseline}: Sweeps curated E-GMP ECU/DID ranges ({@code 7E2} VCU,
 *     {@code 7C6} CLU, {@code 7D1} IEB, {@code 770} IGMP, {@code 730} ADAS/IMU, {@code 7D0} RDR,
 *     {@code 7C4} MFC, {@code 7E3} MCU, {@code 7E4} BMS) using fast 3-strike skip on unreachable
 *     ECUs, then captures {@code BASELINE_1} and {@code BASELINE_2} back-to-back to auto-tag
 *     free-running/jittery bytes as {@code [NOISY]}.
 *  2. {@link #captureLabeledSnapshot}: Rapidly re-reads ONLY the discovered positive DIDs (~1.5-3s)
 *     for each user-labeled state ({@code L0}, {@code L1}, {@code L2}, {@code L3}, {@code i-Pedal},
 *     {@code Auto}, {@code Hold OFF}, {@code Hold ON}, {@code DriveMode}, {@code SCC}, etc.) and
 *     ranks clean byte/bit diffs across snapshots.
 *
 * Hard safety invariants:
 *  - Every transmitted command is checked with {@link Elm327BrakeProtocol#isSafeProbeCommand(String)}.
 *  - Never sends write ({@code 2E}), IOControl ({@code 2F}), routine ({@code 31}), session ({@code 10}),
 *    reset ({@code 11}), clear DTC ({@code 14}), security ({@code 27}), or ISO 14229 VIN/ID
 *    ({@code 22F1xx}) requests.
 *  - Pure Java 8 (zero Android dependencies) for deterministic host-JVM unit testing.
 */
public final class ObdUdsDiffProbe {

    public interface Transport {
        /**
         * Sends one strictly validated probe command over the active ELM327 link and returns
         * the raw response up to the {@code >} prompt, or {@code null} on timeout/disconnect.
         */
        String sendProbeCommand(String cmd, long timeoutMs);
    }

    public interface ProgressListener {
        void onProgress(int completedSteps, int totalSteps, String statusMessage);
    }

    public static final class EcuTarget {
        public final String shortName;
        public final String description;
        public final int txCanId;
        public final int rxCanId;
        public final int priority;
        public final int[] candidateDids;

        public EcuTarget(
                String shortName,
                String description,
                int txCanId,
                int rxCanId,
                int priority,
                int[] candidateDids) {
            this.shortName = shortName;
            this.description = description;
            this.txCanId = txCanId;
            this.rxCanId = rxCanId;
            this.priority = priority;
            this.candidateDids = candidateDids == null ? new int[0] : candidateDids.clone();
        }

        public String txHex() {
            return String.format(Locale.US, "%03X", Integer.valueOf(txCanId));
        }

        public String rxHex() {
            return String.format(Locale.US, "%03X", Integer.valueOf(rxCanId));
        }
    }

    public static final class DiscoveredDid {
        public final String ecuName;
        public final int txCanId;
        public final int rxCanId;
        public final int priority;
        public final int did;
        public final String key;       // e.g. "7E2/22E004"
        public final String cmd;       // e.g. "22E004"
        public final int payloadLen;   // total UDS bytes including 62 XX YY
        public final long discoveryRttMs;

        public DiscoveredDid(
                String ecuName,
                int txCanId,
                int rxCanId,
                int priority,
                int did,
                int payloadLen,
                long discoveryRttMs) {
            this.ecuName = ecuName;
            this.txCanId = txCanId;
            this.rxCanId = rxCanId;
            this.priority = priority;
            this.did = did;
            this.cmd = String.format(Locale.US, "22%04X", Integer.valueOf(did));
            this.key = String.format(Locale.US, "%03X/%s", Integer.valueOf(txCanId), this.cmd);
            this.payloadLen = payloadLen;
            this.discoveryRttMs = discoveryRttMs;
        }
    }

    public static final class EcuSweepStats {
        public final String ecuName;
        public final String description;
        public final int txCanId;
        public final int rxCanId;
        public int probedCount;
        public int positiveCount;
        public int negativeNrcCount;
        public int allAaCount;
        public int noDataCount;
        public boolean fastSkipped;
        public long totalRttMs;
        public final Map<Integer, Integer> nrcHistogram = new TreeMap<Integer, Integer>();

        EcuSweepStats(EcuTarget t) {
            this.ecuName = t.shortName;
            this.description = t.description;
            this.txCanId = t.txCanId;
            this.rxCanId = t.rxCanId;
        }

        public long avgRttMs() {
            return probedCount > 0 ? (totalRttMs / probedCount) : 0L;
        }
    }

    public static final class Snapshot {
        public final int seq;
        public final String label;
        public final boolean isBaseline;
        public final long wallTimeMs;
        public final long durationMs;
        public final String vehicleContext;
        public final Map<String, byte[]> payloads; // key = "7E2/22E004" -> UDS bytes starting at 0x62

        public Snapshot(
                int seq,
                String label,
                boolean isBaseline,
                long wallTimeMs,
                long durationMs,
                String vehicleContext,
                Map<String, byte[]> payloads) {
            this.seq = seq;
            this.label = label == null ? "" : label;
            this.isBaseline = isBaseline;
            this.wallTimeMs = wallTimeMs;
            this.durationMs = durationMs;
            this.vehicleContext = vehicleContext == null ? "" : vehicleContext;
            Map<String, byte[]> copy = new LinkedHashMap<String, byte[]>();
            if (payloads != null) {
                for (Map.Entry<String, byte[]> e : payloads.entrySet()) {
                    if (e.getKey() != null && e.getValue() != null) {
                        copy.put(e.getKey(), Arrays.copyOf(e.getValue(), e.getValue().length));
                    }
                }
            }
            this.payloads = Collections.unmodifiableMap(copy);
        }
    }

    public static final class ByteDiffEntry {
        public final String didKey;      // e.g. "7E2/22E004"
        public final String ecuName;     // e.g. "VCU"
        public final int ecuPriority;
        public final int byteIndex;      // UDS index (3 = first byte after 62 XX YY)
        public final boolean noisyInBaseline;
        public final int xorMask;        // bitwise OR of all transitions across labeled snapshots
        public final int changedTransitions;
        public final int uniqueValueCount;
        public final List<String> labelSequence; // parallel to values
        public final List<Integer> values;       // -1 if missing in that snapshot

        ByteDiffEntry(
                String didKey,
                String ecuName,
                int ecuPriority,
                int byteIndex,
                boolean noisyInBaseline,
                int xorMask,
                int changedTransitions,
                int uniqueValueCount,
                List<String> labelSequence,
                List<Integer> values) {
            this.didKey = didKey;
            this.ecuName = ecuName;
            this.ecuPriority = ecuPriority;
            this.byteIndex = byteIndex;
            this.noisyInBaseline = noisyInBaseline;
            this.xorMask = xorMask;
            this.changedTransitions = changedTransitions;
            this.uniqueValueCount = uniqueValueCount;
            this.labelSequence = Collections.unmodifiableList(labelSequence);
            this.values = Collections.unmodifiableList(values);
        }

        public String byteCoordinate() {
            return didKey + " uds[" + byteIndex + "]";
        }

        public String formatCompactSeries() {
            StringBuilder sb = new StringBuilder(96);
            for (int i = 0; i < labelSequence.size(); i++) {
                if (i > 0) sb.append(" | ");
                sb.append(labelSequence.get(i)).append('=');
                int v = values.get(i).intValue();
                if (v < 0) {
                    sb.append("--");
                } else {
                    sb.append(String.format(Locale.US, "%02X", Integer.valueOf(v)));
                }
            }
            return sb.toString();
        }
    }

    public static final class OperationResult {
        public final boolean ok;
        public final boolean cancelled;
        public final int discoveredDidCount;
        public final int snapshotCount;
        public final int cleanDiffByteCount;
        public final String summary;

        public OperationResult(
                boolean ok,
                boolean cancelled,
                int discoveredDidCount,
                int snapshotCount,
                int cleanDiffByteCount,
                String summary) {
            this.ok = ok;
            this.cancelled = cancelled;
            this.discoveredDidCount = discoveredDidCount;
            this.snapshotCount = snapshotCount;
            this.cleanDiffByteCount = cleanDiffByteCount;
            this.summary = summary == null ? "" : summary;
        }
    }

    private static final int FAST_SKIP_CONSECUTIVE_NO_DATA = 3;
    private static final long DISCOVERY_CMD_TIMEOUT_MS = 1200L;
    private static final long SNAPSHOT_CMD_TIMEOUT_MS = 1800L;
    private static final long HEADER_CMD_TIMEOUT_MS = 700L;
    private static final long BASELINE_GAP_MS = 350L;

    public static final List<EcuTarget> DEFAULT_EGMP_TARGETS = buildDefaultEgmpTargets();

    private final List<EcuTarget> targets;
    private final long baselineGapMs;

    private final List<EcuSweepStats> sweepStats = new ArrayList<EcuSweepStats>();
    private final List<DiscoveredDid> discoveredDids = new ArrayList<DiscoveredDid>();
    private final Map<String, DiscoveredDid> discoveredByKey = new LinkedHashMap<String, DiscoveredDid>();
    private final List<Snapshot> snapshots = new ArrayList<Snapshot>();
    private final Set<String> noisyByteCoords = new LinkedHashSet<String>();
    private final Map<String, Integer> customLabelCounts = new LinkedHashMap<String, Integer>();

    private volatile boolean busy;
    private volatile String activeStatusLine = "Idle — shift to D (hold brake or Auto-Hold), then tap Sweep & Baseline.";
    private long discoveryWallMs;
    private long discoveryDurationMs;
    private int customSnapSeq;

    public ObdUdsDiffProbe() {
        this(DEFAULT_EGMP_TARGETS, BASELINE_GAP_MS);
    }

    public ObdUdsDiffProbe(List<EcuTarget> targets, long baselineGapMs) {
        this.targets = targets == null
                ? DEFAULT_EGMP_TARGETS
                : Collections.unmodifiableList(new ArrayList<EcuTarget>(targets));
        this.baselineGapMs = Math.max(0L, baselineGapMs);
    }

    private static List<EcuTarget> buildDefaultEgmpTargets() {
        List<EcuTarget> list = new ArrayList<EcuTarget>();
        // 1. VCU (7E2 -> 7EA): Primary owner of regen level, Auto Regen, paddle logic, drive mode
        list.add(new EcuTarget(
                "VCU",
                "Vehicle Control Unit (regen, paddles, drive mode)",
                0x7E2, 0x7EA, 1,
                concatRanges(
                        range(0xE001, 0xE01F),
                        range(0x0100, 0x010F),
                        range(0xC001, 0xC00C))));
        // 2. CLU (7C6 -> 7CE): Instrument Cluster (Lv0..Lv3/MAX/AUTO, AUTO HOLD, SCC icons)
        list.add(new EcuTarget(
                "CLU",
                "Instrument Cluster (regen/Auto-Hold/SCC display)",
                0x7C6, 0x7CE, 2,
                concatRanges(
                        range(0xB001, 0xB014),
                        range(0x0100, 0x0108))));
        // 3. IEB (7D1 -> 7D9): Integrated Electronic Brake / ABS / ESC (Auto-Hold, cooperative regen)
        list.add(new EcuTarget(
                "IEB",
                "ABS / ESC / IEB (Auto-Hold, EPB, regen blending)",
                0x7D1, 0x7D9, 3,
                concatRanges(
                        range(0x0100, 0x010A),
                        range(0xC101, 0xC10A))));
        // 4. IGMP (770 -> 778): Central Gateway / Body (22BC06 brake light & neighbors)
        list.add(new EcuTarget(
                "IGMP",
                "ICU / IGMP Gateway (22BC06 brake lamp & body)",
                0x770, 0x778, 4,
                new int[] { 0xBC01, 0xBC03, 0xBC04, 0xBC05, 0xBC06, 0xBC07, 0xBC09, 0xBC10 }));
        // 5. ADAS / IMU (730 -> 738): Longitudinal IMU accel & HD wheel speeds
        list.add(new EcuTarget(
                "ADAS",
                "ADAS / IMU (22F010 longitudinal accel & wheel speed)",
                0x730, 0x738, 5,
                concatRanges(
                        new int[] { 0xF010, 0xF011, 0xF012 },
                        range(0x0100, 0x0104))));
        // 6. RDR (7D0 -> 7D8): Front Radar / Smart Cruise Control (fast-skipped if blocked)
        list.add(new EcuTarget(
                "RDR",
                "Front Radar / SCC (fast-skipped if gateway blocks)",
                0x7D0, 0x7D8, 6,
                concatRanges(
                        range(0x0100, 0x0106),
                        range(0xD001, 0xD006),
                        new int[] { 0xF010 })));
        // 7. MFC (7C4 -> 7CC): Front Camera / ADAS (fast-skipped if blocked)
        list.add(new EcuTarget(
                "MFC",
                "Front Camera / ADAS (fast-skipped if gateway blocks)",
                0x7C4, 0x7CC, 7,
                concatRanges(
                        range(0x0100, 0x0106),
                        range(0xC401, 0xC404),
                        new int[] { 0xF010 })));
        // 8. MCU (7E3 -> 7EB): Rear Motor Control Unit (actual motor torque Nm reference)
        list.add(new EcuTarget(
                "MCU",
                "Motor Control Unit (actual motor torque Nm)",
                0x7E3, 0x7EB, 8,
                new int[] { 0xE001, 0xE002 }));
        // 9. BMS (7E4 -> 7EC): HV Battery Management System (HV regen current/power reference)
        list.add(new EcuTarget(
                "BMS",
                "HV BMS (220101 pack current/voltage regen proxy)",
                0x7E4, 0x7EC, 9,
                new int[] { 0x0101 }));
        return Collections.unmodifiableList(list);
    }

    private static int[] range(int startInclusive, int endInclusive) {
        if (endInclusive < startInclusive) return new int[0];
        int[] out = new int[endInclusive - startInclusive + 1];
        for (int i = 0; i < out.length; i++) {
            out[i] = startInclusive + i;
        }
        return out;
    }

    private static int[] concatRanges(int[]... parts) {
        int total = 0;
        for (int i = 0; i < parts.length; i++) {
            total += parts[i].length;
        }
        int[] out = new int[total];
        int pos = 0;
        for (int i = 0; i < parts.length; i++) {
            System.arraycopy(parts[i], 0, out, pos, parts[i].length);
            pos += parts[i].length;
        }
        return out;
    }

    public boolean isBusy() {
        return busy;
    }

    public String getActiveStatusLine() {
        return activeStatusLine;
    }

    public synchronized boolean hasDiscovery() {
        return !discoveredDids.isEmpty();
    }

    public synchronized int getDiscoveredDidCount() {
        return discoveredDids.size();
    }

    public synchronized int getSnapshotCount() {
        return snapshots.size();
    }

    public synchronized int getLabeledSnapshotCount() {
        int c = 0;
        for (int i = 0; i < snapshots.size(); i++) {
            if (!snapshots.get(i).isBaseline) {
                c++;
            }
        }
        return c;
    }

    public synchronized List<DiscoveredDid> getDiscoveredDidsSnapshot() {
        return new ArrayList<DiscoveredDid>(discoveredDids);
    }

    public synchronized List<Snapshot> getSnapshotsCopy() {
        return new ArrayList<Snapshot>(snapshots);
    }

    public synchronized Set<String> getNoisyByteCoordsCopy() {
        return new LinkedHashSet<String>(noisyByteCoords);
    }

    public synchronized void clear() {
        sweepStats.clear();
        discoveredDids.clear();
        discoveredByKey.clear();
        snapshots.clear();
        noisyByteCoords.clear();
        customLabelCounts.clear();
        discoveryWallMs = 0L;
        discoveryDurationMs = 0L;
        customSnapSeq = 0;
        activeStatusLine = "Cleared — shift to D (hold brake or Auto-Hold), then tap Sweep & Baseline.";
    }

    /**
     * Stage 1: Sweeps all configured E-GMP ECUs for positive UDS {@code 0x22} DIDs, then captures
     * {@code BASELINE_1} and {@code BASELINE_2} back-to-back to auto-detect noisy/jittery bytes.
     */
    public OperationResult runDiscoveryAndBaseline(
            Transport transport,
            String vehicleContext,
            ProgressListener progress,
            AtomicBoolean cancelFlag) {
        if (transport == null) {
            return new OperationResult(false, false, 0, 0, 0,
                    "OBD not connected. Connect VEEPEAK BLE (or 127.0.0.1 bridge) first.");
        }
        busy = true;
        long startWall = System.currentTimeMillis();
        long startNano = System.nanoTime();
        int totalCandidateDids = 0;
        for (int i = 0; i < targets.size(); i++) {
            totalCandidateDids += targets.get(i).candidateDids.length;
        }
        int completedDids = 0;

        List<EcuSweepStats> newStats = new ArrayList<EcuSweepStats>();
        List<DiscoveredDid> foundDids = new ArrayList<DiscoveredDid>();

        try {
            // Ensure fast, deterministic ELM327 framing before sweeping
            sendValidated(transport, "ATST19", HEADER_CMD_TIMEOUT_MS);

            for (int tIdx = 0; tIdx < targets.size(); tIdx++) {
                if (isCancelled(cancelFlag)) {
                    activeStatusLine = "Sweep cancelled by user.";
                    return new OperationResult(false, true, foundDids.size(), 0, 0, activeStatusLine);
                }
                EcuTarget target = targets.get(tIdx);
                EcuSweepStats stats = new EcuSweepStats(target);
                newStats.add(stats);

                String txCmd = "ATSH" + target.txHex();
                String rxCmd = "ATCRA" + target.rxHex();
                sendValidated(transport, txCmd, HEADER_CMD_TIMEOUT_MS);
                sendValidated(transport, rxCmd, HEADER_CMD_TIMEOUT_MS);

                int consecutiveNoData = 0;
                for (int dIdx = 0; dIdx < target.candidateDids.length; dIdx++) {
                    if (isCancelled(cancelFlag)) {
                        activeStatusLine = "Sweep cancelled by user.";
                        return new OperationResult(false, true, foundDids.size(), 0, 0, activeStatusLine);
                    }
                    int did = target.candidateDids[dIdx];
                    completedDids++;
                    if (!Elm327BrakeProtocol.isSafeProbeDid(did)) {
                        continue;
                    }
                    String didCmd = String.format(Locale.US, "22%04X", Integer.valueOf(did));
                    String status = String.format(
                            Locale.US,
                            "Sweeping %s (%s) %s  [%d/%d · found %d DIDs]",
                            target.shortName,
                            target.txHex(),
                            didCmd,
                            Integer.valueOf(completedDids),
                            Integer.valueOf(totalCandidateDids),
                            Integer.valueOf(foundDids.size()));
                    activeStatusLine = status;
                    notifyProgress(progress, completedDids, totalCandidateDids + 2, status);

                    long qStart = System.nanoTime();
                    String raw = sendValidated(transport, didCmd, DISCOVERY_CMD_TIMEOUT_MS);
                    long rttMs = Math.max(0L, (System.nanoTime() - qStart) / 1_000_000L);
                    stats.probedCount++;
                    stats.totalRttMs += rttMs;

                    Elm327BrakeProtocol.Uds22Result res =
                            Elm327BrakeProtocol.decodeUds22Response(raw, target.rxCanId, did);
                    if (res.kind == Elm327BrakeProtocol.Uds22Result.Kind.POSITIVE && res.payload != null) {
                        stats.positiveCount++;
                        consecutiveNoData = 0;
                        foundDids.add(new DiscoveredDid(
                                target.shortName,
                                target.txCanId,
                                target.rxCanId,
                                target.priority,
                                did,
                                res.payload.length,
                                rttMs));
                    } else if (res.kind == Elm327BrakeProtocol.Uds22Result.Kind.NEGATIVE_NRC) {
                        stats.negativeNrcCount++;
                        consecutiveNoData = 0;
                        Integer prev = stats.nrcHistogram.get(Integer.valueOf(res.nrc));
                        stats.nrcHistogram.put(
                                Integer.valueOf(res.nrc),
                                Integer.valueOf(prev == null ? 1 : prev.intValue() + 1));
                    } else if (res.kind == Elm327BrakeProtocol.Uds22Result.Kind.ALL_AA_PADDING) {
                        stats.allAaCount++;
                        consecutiveNoData = 0;
                    } else {
                        stats.noDataCount++;
                        consecutiveNoData++;
                        if (stats.positiveCount == 0
                                && stats.negativeNrcCount == 0
                                && stats.allAaCount == 0
                                && consecutiveNoData >= FAST_SKIP_CONSECUTIVE_NO_DATA) {
                            stats.fastSkipped = true;
                            int skipped = target.candidateDids.length - 1 - dIdx;
                            completedDids += Math.max(0, skipped);
                            break;
                        }
                    }
                }
            }

            if (foundDids.isEmpty()) {
                synchronized (this) {
                    sweepStats.clear();
                    sweepStats.addAll(newStats);
                    discoveredDids.clear();
                    discoveredByKey.clear();
                    snapshots.clear();
                    noisyByteCoords.clear();
                    discoveryWallMs = startWall;
                    discoveryDurationMs = Math.max(1L, (System.nanoTime() - startNano) / 1_000_000L);
                }
                activeStatusLine = "Sweep found 0 answering DIDs (is vehicle in READY / IG ON?).";
                return new OperationResult(false, false, 0, 0, 0, activeStatusLine);
            }

            // Capture BASELINE_1 and BASELINE_2 back-to-back to auto-detect noisy bytes
            activeStatusLine = "Capturing BASELINE_1 (" + foundDids.size() + " DIDs)...";
            notifyProgress(progress, totalCandidateDids + 1, totalCandidateDids + 2, activeStatusLine);
            Snapshot base1 = readDiscoveredSnapshot(
                    transport, foundDids, 1, "BASELINE_1", true, vehicleContext, cancelFlag);
            if (isCancelled(cancelFlag) || base1 == null) {
                activeStatusLine = "Cancelled during BASELINE_1.";
                return new OperationResult(false, true, foundDids.size(), 0, 0, activeStatusLine);
            }

            if (baselineGapMs > 0L) {
                try {
                    Thread.sleep(baselineGapMs);
                } catch (InterruptedException ie) {
                    Thread.currentThread().interrupt();
                }
            }

            activeStatusLine = "Capturing BASELINE_2 (noise filter)...";
            notifyProgress(progress, totalCandidateDids + 2, totalCandidateDids + 2, activeStatusLine);
            Snapshot base2 = readDiscoveredSnapshot(
                    transport, foundDids, 2, "BASELINE_2", true, vehicleContext, cancelFlag);
            if (isCancelled(cancelFlag) || base2 == null) {
                activeStatusLine = "Cancelled during BASELINE_2.";
                return new OperationResult(false, true, foundDids.size(), 1, 0, activeStatusLine);
            }

            Set<String> detectedNoisy = computeNoisyByteCoords(base1, base2);
            long totalMs = Math.max(1L, (System.nanoTime() - startNano) / 1_000_000L);
            int answeringEcus = countAnsweringEcus(newStats);

            synchronized (this) {
                sweepStats.clear();
                sweepStats.addAll(newStats);
                discoveredDids.clear();
                discoveredDids.addAll(foundDids);
                discoveredByKey.clear();
                for (int i = 0; i < foundDids.size(); i++) {
                    DiscoveredDid dd = foundDids.get(i);
                    discoveredByKey.put(dd.key, dd);
                }
                snapshots.clear();
                snapshots.add(base1);
                snapshots.add(base2);
                noisyByteCoords.clear();
                noisyByteCoords.addAll(detectedNoisy);
                customLabelCounts.clear();
                discoveryWallMs = startWall;
                discoveryDurationMs = totalMs;
                customSnapSeq = 0;
            }

            String summary = String.format(
                    Locale.US,
                    "Ready: %d DIDs across %d ECUs (%.1fs) · %d noisy bytes filtered. Now tap L0..Auto!",
                    Integer.valueOf(foundDids.size()),
                    Integer.valueOf(answeringEcus),
                    Float.valueOf(totalMs / 1000.0f),
                    Integer.valueOf(detectedNoisy.size()));
            activeStatusLine = summary;
            return new OperationResult(true, false, foundDids.size(), 2, 0, summary);
        } finally {
            busy = false;
        }
    }

    /**
     * Stage 2: Rapidly queries ONLY the discovered positive DIDs (~1.5-3s) and stores a labeled
     * snapshot (e.g. {@code L0}, {@code L1}, {@code L2}, {@code L3}, {@code i-Pedal}, {@code Auto},
     * {@code Hold ON}, {@code Hold OFF}, {@code SCC}).
     */
    public OperationResult captureLabeledSnapshot(
            Transport transport,
            String rawLabel,
            String vehicleContext,
            ProgressListener progress,
            AtomicBoolean cancelFlag) {
        if (transport == null) {
            return new OperationResult(false, false, getDiscoveredDidCount(), getSnapshotCount(), 0,
                    "OBD not connected.");
        }
        List<DiscoveredDid> dids;
        int nextSeq;
        String finalLabel;
        synchronized (this) {
            if (discoveredDids.isEmpty()) {
                return new OperationResult(false, false, 0, 0, 0,
                        "Run '1. Sweep & Baseline' first while connected to OBD.");
            }
            dids = new ArrayList<DiscoveredDid>(discoveredDids);
            nextSeq = snapshots.size() + 1;
            String base = (rawLabel == null || rawLabel.trim().isEmpty())
                    ? ("Custom#" + (++customSnapSeq))
                    : rawLabel.trim();
            Integer seen = customLabelCounts.get(base);
            if (seen == null) {
                customLabelCounts.put(base, Integer.valueOf(1));
                finalLabel = base;
            } else {
                int n = seen.intValue() + 1;
                customLabelCounts.put(base, Integer.valueOf(n));
                finalLabel = base + "#" + n;
            }
        }

        busy = true;
        try {
            String msg = "Capturing [" + finalLabel + "] (" + dids.size() + " DIDs)...";
            activeStatusLine = msg;
            notifyProgress(progress, 0, dids.size(), msg);

            Snapshot snap = readDiscoveredSnapshot(
                    transport, dids, nextSeq, finalLabel, false, vehicleContext, cancelFlag);
            if (isCancelled(cancelFlag) || snap == null) {
                activeStatusLine = "Snapshot [" + finalLabel + "] cancelled.";
                return new OperationResult(false, true, dids.size(), getSnapshotCount(), 0, activeStatusLine);
            }

            List<ByteDiffEntry> cleanDiffs;
            int totalSnaps;
            synchronized (this) {
                snapshots.add(snap);
                totalSnaps = snapshots.size();
                cleanDiffs = computeRankedByteDiffsLocked(false);
            }

            String summary = String.format(
                    Locale.US,
                    "Captured %s (%d/%d DIDs in %.1fs) · %d clean candidate byte%s across %d snaps",
                    finalLabel,
                    Integer.valueOf(snap.payloads.size()),
                    Integer.valueOf(dids.size()),
                    Float.valueOf(snap.durationMs / 1000.0f),
                    Integer.valueOf(cleanDiffs.size()),
                    cleanDiffs.size() == 1 ? "" : "s",
                    Integer.valueOf(totalSnaps));
            activeStatusLine = summary;
            notifyProgress(progress, dids.size(), dids.size(), summary);
            return new OperationResult(true, false, dids.size(), totalSnaps, cleanDiffs.size(), summary);
        } finally {
            busy = false;
        }
    }

    private Snapshot readDiscoveredSnapshot(
            Transport transport,
            List<DiscoveredDid> dids,
            int seq,
            String label,
            boolean isBaseline,
            String vehicleContext,
            AtomicBoolean cancelFlag) {
        long wallNow = System.currentTimeMillis();
        long startNano = System.nanoTime();
        Map<String, byte[]> payloads = new LinkedHashMap<String, byte[]>();

        // Slightly more generous per-frame wait during snapshot reads so large multi-frame DIDs
        // (e.g. 7E3 22E001 = 203 B, 7E4 220101 = 62 B, 7D1 220104 = 48 B) never truncate.
        sendValidated(transport, "ATST28", HEADER_CMD_TIMEOUT_MS);

        int currentTx = -1;
        for (int i = 0; i < dids.size(); i++) {
            if (isCancelled(cancelFlag)) {
                return null;
            }
            DiscoveredDid dd = dids.get(i);
            if (dd.txCanId != currentTx) {
                sendValidated(transport,
                        String.format(Locale.US, "ATSH%03X", Integer.valueOf(dd.txCanId)),
                        HEADER_CMD_TIMEOUT_MS);
                sendValidated(transport,
                        String.format(Locale.US, "ATCRA%03X", Integer.valueOf(dd.rxCanId)),
                        HEADER_CMD_TIMEOUT_MS);
                currentTx = dd.txCanId;
            }
            String raw = sendValidated(transport, dd.cmd, SNAPSHOT_CMD_TIMEOUT_MS);
            Elm327BrakeProtocol.Uds22Result res =
                    Elm327BrakeProtocol.decodeUds22Response(raw, dd.rxCanId, dd.did);
            if (res.kind == Elm327BrakeProtocol.Uds22Result.Kind.POSITIVE && res.payload != null) {
                payloads.put(dd.key, res.payload);
            }
        }

        long durationMs = Math.max(1L, (System.nanoTime() - startNano) / 1_000_000L);
        return new Snapshot(seq, label, isBaseline, wallNow, durationMs, vehicleContext, payloads);
    }

    private static Set<String> computeNoisyByteCoords(Snapshot base1, Snapshot base2) {
        Set<String> noisy = new LinkedHashSet<String>();
        if (base1 == null || base2 == null) {
            return noisy;
        }
        for (Map.Entry<String, byte[]> e : base1.payloads.entrySet()) {
            String key = e.getKey();
            byte[] a = e.getValue();
            byte[] b = base2.payloads.get(key);
            if (a == null || b == null) continue;
            int minLen = Math.min(a.length, b.length);
            // Data bytes start at UDS index 3 (after 62 didHi didLo)
            for (int idx = 3; idx < minLen; idx++) {
                if ((a[idx] & 0xFF) != (b[idx] & 0xFF)) {
                    noisy.add(coordKey(key, idx));
                }
            }
        }
        return noisy;
    }

    /**
     * Computes ranked byte-level diffs across all captured snapshots.
     *
     * @param includeNoisy false to return ONLY clean candidate bytes (stable in BASELINE_1 vs BASELINE_2);
     *                     true to return ONLY baseline-noisy bytes.
     */
    public synchronized List<ByteDiffEntry> computeRankedByteDiffs(boolean includeNoisy) {
        return computeRankedByteDiffsLocked(includeNoisy);
    }

    private List<ByteDiffEntry> computeRankedByteDiffsLocked(boolean includeNoisy) {
        List<ByteDiffEntry> out = new ArrayList<ByteDiffEntry>();
        if (snapshots.size() < 2) {
            return out;
        }
        // Build ordered comparison series: BASELINE_1 + all non-baseline labeled snapshots
        List<Snapshot> series = new ArrayList<Snapshot>();
        Snapshot base1 = null;
        for (int i = 0; i < snapshots.size(); i++) {
            Snapshot s = snapshots.get(i);
            if (s.isBaseline) {
                if (base1 == null) {
                    base1 = s;
                }
            } else {
                series.add(s);
            }
        }
        if (series.isEmpty()) {
            // Only baseline captures so far
            if (includeNoisy) {
                series.addAll(snapshots);
            } else {
                return out;
            }
        } else if (base1 != null) {
            series.add(0, base1);
        }

        List<String> labels = new ArrayList<String>(series.size());
        for (int i = 0; i < series.size(); i++) {
            labels.add(series.get(i).label);
        }

        for (int dIdx = 0; dIdx < discoveredDids.size(); dIdx++) {
            DiscoveredDid dd = discoveredDids.get(dIdx);
            int maxLen = 0;
            for (int sIdx = 0; sIdx < series.size(); sIdx++) {
                byte[] p = series.get(sIdx).payloads.get(dd.key);
                if (p != null && p.length > maxLen) {
                    maxLen = p.length;
                }
            }
            for (int bIdx = 3; bIdx < maxLen; bIdx++) {
                boolean isNoisy = noisyByteCoords.contains(coordKey(dd.key, bIdx));
                if (isNoisy != includeNoisy) {
                    continue;
                }
                List<Integer> vals = new ArrayList<Integer>(series.size());
                Set<Integer> distinct = new LinkedHashSet<Integer>();
                int prevVal = -1;
                int transitions = 0;
                int xorMask = 0;
                for (int sIdx = 0; sIdx < series.size(); sIdx++) {
                    byte[] p = series.get(sIdx).payloads.get(dd.key);
                    int v = (p != null && bIdx < p.length) ? (p[bIdx] & 0xFF) : -1;
                    vals.add(Integer.valueOf(v));
                    if (v >= 0) {
                        distinct.add(Integer.valueOf(v));
                        if (prevVal >= 0 && v != prevVal) {
                            transitions++;
                            xorMask |= (v ^ prevVal);
                        }
                        prevVal = v;
                    }
                }
                if (distinct.size() >= 2) {
                    out.add(new ByteDiffEntry(
                            dd.key,
                            dd.ecuName,
                            dd.priority,
                            bIdx,
                            isNoisy,
                            xorMask,
                            transitions,
                            distinct.size(),
                            labels,
                            vals));
                }
            }
        }

        // Rank by: ECU priority (VCU -> CLU -> IEB -> IGMP -> ADAS -> RDR -> MFC -> MCU -> BMS),
        // then higher distinct-value richness (discrete enum tracking 3..6 states beats 1-shot glitch),
        // then DID key & byte offset.
        Collections.sort(out, new Comparator<ByteDiffEntry>() {
            @Override
            public int compare(ByteDiffEntry a, ByteDiffEntry b) {
                if (a.ecuPriority != b.ecuPriority) {
                    return a.ecuPriority < b.ecuPriority ? -1 : 1;
                }
                if (a.uniqueValueCount != b.uniqueValueCount) {
                    return b.uniqueValueCount < a.uniqueValueCount ? -1 : 1;
                }
                int kCmp = a.didKey.compareTo(b.didKey);
                if (kCmp != 0) return kCmp;
                return a.byteIndex < b.byteIndex ? -1 : (a.byteIndex > b.byteIndex ? 1 : 0);
            }
        });
        return out;
    }

    /**
     * Compact live view rendered inside the Gen5W head-unit UDS Probe panel.
     */
    public synchronized String buildCompactScreenSummary() {
        StringBuilder sb = new StringBuilder(2048);
        if (discoveredDids.isEmpty()) {
            sb.append("HOW TO RUN (60 seconds, 100% read-only UDS 0x22):\n");
            sb.append("  1. Vehicle READY, shift to D (hold brake or Auto-Hold).\n");
            sb.append("  2. Tap [1. Sweep & Baseline] (~12s) to discover answering E-GMP DIDs\n");
            sb.append("     across VCU (7E2), CLU (7C6), IEB (7D1), IGMP (770), ADAS (730),\n");
            sb.append("     RDR (7D0), MFC (7C4), MCU (7E3), and BMS (7E4).\n");
            sb.append("  3. Click paddles to each regen state and tap the matching button:\n");
            sb.append("     [L0] -> [L1] -> [L2] -> [L3] -> [i-Pedal] -> [Auto]\n");
            sb.append("  4. Optional: toggle Auto-Hold ([Hold OFF] / [Hold ON]), [DriveMode],\n");
            sb.append("     [Paddle -] (while holding left paddle), or [SCC].\n");
            sb.append("  5. Tap [Upload Cloud] (uploads to brake-indicator-logs/probes/ or\n");
            sb.append("     spools to disk until Home Wi-Fi) or [Save USB].\n");
            if (!sweepStats.isEmpty()) {
                sb.append("\nLast sweep found 0 answering DIDs:\n");
                for (int i = 0; i < sweepStats.size(); i++) {
                    EcuSweepStats st = sweepStats.get(i);
                    sb.append(String.format(Locale.US, "  %s (%03X): pos=%d nrc=%d noData=%d%s\n",
                            st.ecuName, Integer.valueOf(st.txCanId),
                            Integer.valueOf(st.positiveCount),
                            Integer.valueOf(st.negativeNrcCount),
                            Integer.valueOf(st.noDataCount),
                            st.fastSkipped ? " [fast-skipped]" : ""));
                }
            }
            return sb.toString();
        }

        sb.append(String.format(
                Locale.US,
                "DISCOVERED: %d positive DIDs across %d ECUs (%.1fs) | Noise-filtered: %d bytes | Snapshots: %d\n",
                Integer.valueOf(discoveredDids.size()),
                Integer.valueOf(countAnsweringEcus(sweepStats)),
                Float.valueOf(discoveryDurationMs / 1000.0f),
                Integer.valueOf(noisyByteCoords.size()),
                Integer.valueOf(snapshots.size())));

        // Per-ECU one-liner
        sb.append("ECUs: ");
        boolean firstEcu = true;
        for (int i = 0; i < sweepStats.size(); i++) {
            EcuSweepStats st = sweepStats.get(i);
            if (!firstEcu) sb.append(" · ");
            firstEcu = false;
            sb.append(st.ecuName).append('(').append(st.positiveCount).append(')');
        }
        sb.append('\n');

        List<ByteDiffEntry> clean = computeRankedByteDiffsLocked(false);
        List<ByteDiffEntry> noisy = computeRankedByteDiffsLocked(true);

        if (getLabeledSnapshotCount() == 0) {
            sb.append("\nBaseline ready! Now click regen paddles and tap [L0], [L1], [L2], [L3], [i-Pedal], [Auto]...\n");
            sb.append("\nAnswering DIDs:\n");
            for (int i = 0; i < discoveredDids.size(); i++) {
                DiscoveredDid dd = discoveredDids.get(i);
                sb.append(String.format(Locale.US, "  %-4s %-10s  %3d B  (%d ms)\n",
                        dd.ecuName, dd.key, Integer.valueOf(dd.payloadLen), Long.valueOf(dd.discoveryRttMs)));
            }
            return sb.toString();
        }

        sb.append("\n=== CLEAN CANDIDATE DIFFS (").append(clean.size())
          .append(" bytes — stable in baseline) ===\n");
        if (clean.isEmpty()) {
            sb.append("  (none yet — tap another regen/mode state after changing it)\n");
        } else {
            int limit = Math.min(28, clean.size());
            for (int i = 0; i < limit; i++) {
                ByteDiffEntry e = clean.get(i);
                sb.append(String.format(
                        Locale.US,
                        "  %-4s %-17s [mask=%02X, uniq=%d]: %s\n",
                        e.ecuName,
                        e.byteCoordinate(),
                        Integer.valueOf(e.xorMask),
                        Integer.valueOf(e.uniqueValueCount),
                        e.formatCompactSeries()));
            }
            if (clean.size() > limit) {
                sb.append("  ... +").append(clean.size() - limit)
                  .append(" more clean bytes (all included in full upload report)\n");
            }
        }

        if (!noisy.isEmpty()) {
            sb.append("\n(Filtered ").append(noisy.size())
              .append(" baseline-noisy bytes — preserved in full report)\n");
        }

        // Show recent snapshots captured
        sb.append("\nSnapshots: ");
        for (int i = 0; i < snapshots.size(); i++) {
            if (i > 0) sb.append(" -> ");
            sb.append(snapshots.get(i).label);
        }
        sb.append('\n');
        return sb.toString();
    }

    /**
     * Full plain-text forensic diff &amp; raw hex report for GitHub cloud upload or USB export.
     */
    public synchronized String buildFullReport(String obdStatusSummary, String hmgStatusSummary) {
        StringBuilder sb = new StringBuilder(16384);
        SimpleDateFormat fmtFull = new SimpleDateFormat("yyyy-MM-dd HH:mm:ss Z", Locale.US);
        SimpleDateFormat fmtTime = new SimpleDateFormat("HH:mm:ss.SSS", Locale.US);

        sb.append("=== E-GMP Read-Only OBD-II UDS (0x22) Regen / Auto-Hold / SCC Diff Probe ===\n");
        sb.append("Generated       : ").append(fmtFull.format(new Date())).append('\n');
        if (discoveryWallMs > 0L) {
            sb.append("Discovery At    : ").append(fmtFull.format(new Date(discoveryWallMs)))
              .append(String.format(Locale.US, " (%.2fs)\n", Float.valueOf(discoveryDurationMs / 1000.0f)));
        }
        sb.append("OBD Transport   : ").append(obdStatusSummary == null ? "unknown" : obdStatusSummary).append('\n');
        sb.append("HMG-API Status  : ").append(hmgStatusSummary == null ? "unknown" : hmgStatusSummary).append('\n');
        sb.append("Discovered DIDs : ").append(discoveredDids.size())
          .append(" across ").append(countAnsweringEcus(sweepStats)).append(" ECUs\n");
        sb.append("Snapshots       : ").append(snapshots.size())
          .append(" (").append(getLabeledSnapshotCount()).append(" labeled + ")
          .append(snapshots.size() - getLabeledSnapshotCount()).append(" baseline)\n");
        sb.append("Baseline Noisy  : ").append(noisyByteCoords.size()).append(" byte offsets auto-flagged\n");
        sb.append("Byte Indexing   : uds[0..2] = 62 <didHi> <didLo>, payload data starts at uds[3]\n");

        sb.append("\n--- 1. Per-ECU Read-Only UDS Sweep Summary ---\n");
        for (int i = 0; i < sweepStats.size(); i++) {
            EcuSweepStats st = sweepStats.get(i);
            sb.append(String.format(
                    Locale.US,
                    "  %-4s %03X->%03X  probed=%-2d  pos=%-2d  nrc=%-2d  allAA=%-2d  noData=%-2d  avgRtt=%dms%s",
                    st.ecuName,
                    Integer.valueOf(st.txCanId),
                    Integer.valueOf(st.rxCanId),
                    Integer.valueOf(st.probedCount),
                    Integer.valueOf(st.positiveCount),
                    Integer.valueOf(st.negativeNrcCount),
                    Integer.valueOf(st.allAaCount),
                    Integer.valueOf(st.noDataCount),
                    Long.valueOf(st.avgRttMs()),
                    st.fastSkipped ? "  [FAST-SKIPPED]" : ""));
            if (!st.nrcHistogram.isEmpty()) {
                sb.append("  NRCs={");
                boolean first = true;
                for (Map.Entry<Integer, Integer> nrc : st.nrcHistogram.entrySet()) {
                    if (!first) sb.append(", ");
                    first = false;
                    sb.append(String.format(Locale.US, "0x%02X:%d", nrc.getKey(), nrc.getValue()));
                }
                sb.append('}');
            }
            sb.append("  (").append(st.description).append(")\n");
        }

        sb.append("\n--- 2. Discovered Positive DIDs (").append(discoveredDids.size()).append(") ---\n");
        for (int i = 0; i < discoveredDids.size(); i++) {
            DiscoveredDid dd = discoveredDids.get(i);
            sb.append(String.format(
                    Locale.US,
                    "  %-4s %-10s  rx=%03X  len=%3d B (data=%3d B)  discoveryRtt=%dms\n",
                    dd.ecuName,
                    dd.key,
                    Integer.valueOf(dd.rxCanId),
                    Integer.valueOf(dd.payloadLen),
                    Integer.valueOf(Math.max(0, dd.payloadLen - 3)),
                    Long.valueOf(dd.discoveryRttMs)));
        }

        List<ByteDiffEntry> clean = computeRankedByteDiffsLocked(false);
        sb.append("\n--- 3. CLEAN Byte Diff Matrix (").append(clean.size())
          .append(" bytes — stable in BASELINE_1 vs BASELINE_2) ---\n");
        if (clean.isEmpty()) {
            sb.append("  (none)\n");
        } else {
            for (int i = 0; i < clean.size(); i++) {
                ByteDiffEntry e = clean.get(i);
                sb.append(String.format(
                        Locale.US,
                        "  %-4s %-18s  xor=0x%02X  uniq=%-2d  chg=%-2d  |  %s\n",
                        e.ecuName,
                        e.byteCoordinate(),
                        Integer.valueOf(e.xorMask),
                        Integer.valueOf(e.uniqueValueCount),
                        Integer.valueOf(e.changedTransitions),
                        e.formatCompactSeries()));
            }
        }

        List<ByteDiffEntry> noisy = computeRankedByteDiffsLocked(true);
        sb.append("\n--- 4. BASELINE-NOISY Byte Diff Matrix (").append(noisy.size())
          .append(" bytes — already varied during baseline) ---\n");
        if (noisy.isEmpty()) {
            sb.append("  (none)\n");
        } else {
            for (int i = 0; i < noisy.size(); i++) {
                ByteDiffEntry e = noisy.get(i);
                sb.append(String.format(
                        Locale.US,
                        "  %-4s %-18s  xor=0x%02X  uniq=%-2d  chg=%-2d  |  %s\n",
                        e.ecuName,
                        e.byteCoordinate(),
                        Integer.valueOf(e.xorMask),
                        Integer.valueOf(e.uniqueValueCount),
                        Integer.valueOf(e.changedTransitions),
                        e.formatCompactSeries()));
            }
        }

        sb.append("\n--- 5. Step-by-Step Clean Deltas Between Consecutive Snapshots ---\n");
        for (int i = 1; i < snapshots.size(); i++) {
            Snapshot prev = snapshots.get(i - 1);
            Snapshot cur = snapshots.get(i);
            sb.append(String.format(
                    Locale.US,
                    "  [%s -> %s] (%s, %.2fs, ctx: %s)\n",
                    prev.label,
                    cur.label,
                    fmtTime.format(new Date(cur.wallTimeMs)),
                    Float.valueOf(cur.durationMs / 1000.0f),
                    cur.vehicleContext.isEmpty() ? "none" : cur.vehicleContext));
            int stepDiffs = 0;
            for (int d = 0; d < discoveredDids.size(); d++) {
                DiscoveredDid dd = discoveredDids.get(d);
                byte[] pa = prev.payloads.get(dd.key);
                byte[] pb = cur.payloads.get(dd.key);
                if (pa == null || pb == null) continue;
                int minLen = Math.min(pa.length, pb.length);
                StringBuilder didLine = new StringBuilder();
                for (int b = 3; b < minLen; b++) {
                    int va = pa[b] & 0xFF;
                    int vb = pb[b] & 0xFF;
                    if (va != vb && !noisyByteCoords.contains(coordKey(dd.key, b))) {
                        if (didLine.length() > 0) didLine.append(", ");
                        didLine.append(String.format(
                                Locale.US,
                                "uds[%d]:%02X->%02X(xor=%02X)",
                                Integer.valueOf(b),
                                Integer.valueOf(va),
                                Integer.valueOf(vb),
                                Integer.valueOf(va ^ vb)));
                        stepDiffs++;
                    }
                }
                if (didLine.length() > 0) {
                    sb.append("    ").append(dd.ecuName).append(' ').append(dd.key)
                      .append(" : ").append(didLine).append('\n');
                }
            }
            if (stepDiffs == 0) {
                sb.append("    (no clean byte changes)\n");
            }
        }

        sb.append("\n--- 6. Full Raw Hex Payloads Per Snapshot ---\n");
        for (int i = 0; i < snapshots.size(); i++) {
            Snapshot s = snapshots.get(i);
            sb.append(String.format(
                    Locale.US,
                    "\n[SNAPSHOT #%d %s] time=%s dur=%dms dids=%d ctx=[%s]\n",
                    Integer.valueOf(s.seq),
                    s.label,
                    fmtTime.format(new Date(s.wallTimeMs)),
                    Long.valueOf(s.durationMs),
                    Integer.valueOf(s.payloads.size()),
                    s.vehicleContext));
            for (Map.Entry<String, byte[]> e : s.payloads.entrySet()) {
                sb.append(String.format(
                        Locale.US,
                        "  %-10s (%3d B) : %s\n",
                        e.getKey(),
                        Integer.valueOf(e.getValue().length),
                        Elm327BrakeProtocol.bytesToHex(e.getValue())));
            }
        }

        return sb.toString();
    }

    public synchronized String buildUploadHeadline() {
        List<ByteDiffEntry> clean = computeRankedByteDiffsLocked(false);
        return String.format(
                Locale.US,
                "%d DIDs, %d snaps, %d clean byte diffs",
                Integer.valueOf(discoveredDids.size()),
                Integer.valueOf(snapshots.size()),
                Integer.valueOf(clean.size()));
    }

    private static String sendValidated(Transport transport, String cmd, long timeoutMs) {
        if (transport == null || !Elm327BrakeProtocol.isSafeProbeCommand(cmd)) {
            return null;
        }
        return transport.sendProbeCommand(cmd, timeoutMs);
    }

    private static boolean isCancelled(AtomicBoolean cancelFlag) {
        return cancelFlag != null && cancelFlag.get();
    }

    private static void notifyProgress(ProgressListener l, int done, int total, String msg) {
        if (l != null) {
            try {
                l.onProgress(done, total, msg);
            } catch (Throwable ignored) {}
        }
    }

    private static int countAnsweringEcus(List<EcuSweepStats> stats) {
        int c = 0;
        for (int i = 0; i < stats.size(); i++) {
            if (stats.get(i).positiveCount > 0) {
                c++;
            }
        }
        return c;
    }

    static String coordKey(String didKey, int byteIndex) {
        return didKey + "#" + byteIndex;
    }
}
