package dev.lemoyne.brakeindicator;

import hmgapi.client.Ble;

import java.io.Closeable;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.ConnectException;
import java.net.InetAddress;
import java.net.InetSocketAddress;
import java.net.Socket;
import java.net.SocketTimeoutException;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.concurrent.CopyOnWriteArrayList;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.ThreadFactory;
import java.util.concurrent.atomic.AtomicBoolean;

/**
 * Dual-transport OBD-II IGMP (`770` -> `778`, UDS `22 BC06`) brake-lamp reader built on
 * HMG-API's native Bluetooth Low Energy central (`"ble": {"central": true}`, {@link Ble}):
 *  1. Coexistence-first loopback check: when {@code obd-gen5w}'s ELM327 multiplexer bridge
 *     ({@code 127.0.0.1:<port>}, default 35000) is active and answering {@code ATI}, yields
 *     to {@code 127.0.0.1:<port>} so two apps never interleave stateful {@code ATSH} CAN headers
 *     on a shared {@code @hmgapi-ble} GATT link. Uses pure {@code lo} loopback (never touches
 *     {@code wlan0} or wireless projection).
 *  2. Direct HMG-API BLE central: connects directly via {@code @hmgapi-ble} ({@link Ble}) with
 *     16/128-bit GATT discovery, negotiated ATT MTU chunking, and strict LNEX BVM02 battery
 *     sensor exclusion + {@code PROTECT_CHAR} defense-in-depth.
 */
public final class ObdBrakeClient {

    public interface PairingStore {
        String getMac();
        String getName();
        int getAddrType();
        void save(String mac, String name, int addrType);
        void clear();
    }

    public interface Listener {
        void onObdStateChanged();
    }

    public interface DiagnosticLogger {
        void onDiagnostic(long monoMs, String message);
    }

    public interface ProbeTask {
        void run(ObdUdsDiffProbe.Transport transport);
    }

    public static final class DiscoveredDevice {
        public final String mac;
        public final int addrType;
        public final int rssi;
        public final String name;
        public final boolean likelyObd;
        public final boolean likelyBvm02;
        public final List<String> serviceUuids;

        public DiscoveredDevice(
                String mac,
                int addrType,
                int rssi,
                String name,
                boolean likelyObd,
                boolean likelyBvm02) {
            this(mac, addrType, rssi, name, likelyObd, likelyBvm02, Collections.<String>emptyList());
        }

        public DiscoveredDevice(
                String mac,
                int addrType,
                int rssi,
                String name,
                boolean likelyObd,
                boolean likelyBvm02,
                List<String> serviceUuids) {
            this.mac = mac;
            this.addrType = addrType;
            this.rssi = rssi;
            this.name = name;
            this.likelyObd = likelyObd;
            this.likelyBvm02 = likelyBvm02;
            this.serviceUuids = serviceUuids == null
                    ? Collections.<String>emptyList()
                    : Collections.unmodifiableList(new ArrayList<String>(serviceUuids));
        }
    }

    private final PairingStore store;
    private final boolean testMode;
    private final long monoOriginNano = System.nanoTime();
    private final List<Listener> listeners = new CopyOnWriteArrayList<Listener>();
    private final Map<String, DiscoveredDevice> discovered = new LinkedHashMap<String, DiscoveredDevice>();
    private final Set<String> knownBvm02Macs = Collections.synchronizedSet(new HashSet<String>());
    private final List<String> triedServiceOverrides = new ArrayList<String>();
    private final Map<String, List<String>> discoveredServicesByMac = new LinkedHashMap<String, List<String>>();
    private final Map<String, Map<String, Integer>> discoveredCharsByMac = new LinkedHashMap<String, Map<String, Integer>>();

    private final HmgBleListener bleListener = new HmgBleListener();
    private final Object sessionOpenLock = new Object();
    private final Object coordinatorWaitLock = new Object();
    private final Object diagnosticLock = new Object();
    private volatile Ble bleSession;
    private volatile DiagnosticLogger diagnosticLogger;
    private String lastDiagnosticMsg = "";
    private long lastDiagnosticMonoMs = -60000L;

    private final ExecutorService cmdExecutor = Executors.newSingleThreadExecutor(new ThreadFactory() {
        @Override
        public Thread newThread(Runnable r) {
            Thread t = new Thread(r, "BrakeObdCmd");
            t.setDaemon(true);
            return t;
        }
    });

    private final Elm327BrakeProtocol.PromptBuffer blePromptBuf = new Elm327BrakeProtocol.PromptBuffer();
    private final Object blePromptLock = new Object();
    private String latestBlePrompt = null;

    private final Object notifyReadyLock = new Object();
    private String lastNotifyReadyUuid = "";

    public static final long COLD_BOOT_PARK_DEFER_MS = 45_000L;
    public static final long BT_ON_SETTLE_MS = 2_500L;
    static final String STATUS_COLD_BOOT_PARK = "Standby (cold-boot AA/CarPlay priority in Park)";
    static final String STATUS_BT_SETTLING = "Standby (Bluetooth settling...)";

    private static final java.lang.reflect.Method SYSTEM_ELAPSED_METHOD = resolveSystemElapsedMethod();

    private static java.lang.reflect.Method resolveSystemElapsedMethod() {
        try {
            return Class.forName("android.os.SystemClock").getMethod("elapsedRealtime");
        } catch (Throwable ignored) {
            return null;
        }
    }

    private final AtomicBoolean stopped = new AtomicBoolean(false);
    private volatile boolean enabled = true;
    private volatile boolean vehiclePowerOn = true;
    private volatile boolean inParkAtRest;
    private volatile boolean uiFocused = false;
    private volatile boolean manualConnectOverride = false;
    private volatile boolean coldBootParkGateReleased;
    private volatile boolean sawBtNotOn = false;
    private volatile long btStateOnSinceMonoMs = 0L;
    private volatile long testBootElapsedOverrideMs = Long.MIN_VALUE;
    private volatile int testBtStateOverride = Integer.MIN_VALUE;
    private volatile int bridgePort = 35000;

    // Paired BLE adapter metadata
    private volatile String pairedMac = "";
    private volatile String pairedName = "";
    private volatile int pairedAddrType = -1;

    // HMG-API @hmgapi-ble session state
    private volatile boolean bleBridgeReady = false;
    private volatile boolean bleScanning = false;
    private volatile boolean manualScanActive = false;
    private volatile int scanGeneration = 0;
    private volatile boolean bleConnecting = false;
    private volatile long bleConnectStartedMs = 0L;
    private volatile boolean bleConnected = false;
    private volatile boolean bleGattRejected = false;
    private volatile String bleServiceFilter = null;
    private volatile boolean pendingTargetedSvcRetry = false;
    private volatile boolean forceWakeScanOnNextConnect = false;
    private volatile boolean suppressNextDisconnectBackoff = false;
    private volatile boolean loggedWakeMissInOutage = false;
    private volatile long nextBleReconnectMs = 0L;
    private volatile int bleTimeoutStreak = 0;
    private volatile int lastWakeScanStreak = 0;
    private volatile int lastRecycledStreak = 0;
    private volatile long lastPairedAdvMs = 0L;
    private final Object pairedAdvLock = new Object();
    private volatile int bleChunkBytes = 20;
    private volatile Elm327BrakeProtocol.GattBinding bleBinding = null;
    private volatile List<Elm327BrakeProtocol.GattBinding> bleCandidates = Collections.emptyList();

    // Loopback TCP bridge coexistence state
    private volatile Socket activeBridgeSocket = null;
    private volatile boolean bridgeConnected = false;
    private volatile long bridgeRetryAfterMs = 0L;

    // Shared telemetry snapshot
    private volatile String statusSummary = "Unpaired (Scan BLE or 127.0.0.1:35000)";
    private volatile float pollHz = 0.0f;
    private volatile BrakeEvaluator.ObdSample latestSample = BrakeEvaluator.ObdSample.disconnected();

    // Interleaved read-only E-GMP aux-OBD ground-truth telemetry (BMS 7E4, IEB 7D1, IMU 730)
    private volatile boolean auxTelemetryEnabled = true;
    private volatile float auxContextSpeedKmh = 0.0f;
    private volatile Elm327BrakeProtocol.ObdAuxSnapshot latestAuxSnapshot =
            Elm327BrakeProtocol.ObdAuxSnapshot.empty();
    private volatile int testBridgeMaxReads = 1;
    private volatile long testAuxMinGapMs = 650L;
    private volatile int testAuxMinPollsBetween = 3;
    private volatile long testAuxEdgeQuietMs = 800L;
    private volatile long testAuxBmsIntervalMs = -1L;
    private volatile long testAuxIebIntervalMs = -1L;
    private volatile long testAuxImuIntervalMs = -1L;

    // Exclusive read-only UDS 0x22 probe handshake (serialized on active BLE/bridge poll thread)
    private static final class ProbeJob {
        final ProbeTask task;
        boolean started;
        boolean done;

        ProbeJob(ProbeTask task) {
            this.task = task;
        }
    }

    private final Object probeLock = new Object();
    private ProbeJob activeProbeJob = null;
    private volatile boolean probeRunning = false;

    public ObdBrakeClient(PairingStore store) {
        this(store, false);
    }

    private ObdBrakeClient(PairingStore store, boolean testMode) {
        this.store = store;
        this.testMode = testMode;
        this.inParkAtRest = !testMode;
        this.coldBootParkGateReleased = testMode;
        if (store != null) {
            this.pairedMac = safeUpper(store.getMac());
            this.pairedName = store.getName() == null ? "" : store.getName();
            this.pairedAddrType = store.getAddrType();
        }
        if (!testMode) {
            startCoordinatorLoop();
        }
    }

    /**
     * Deterministic factory for host-JVM unit testing of HMG-API's {@link Ble#attach}
     * streaming protocol + {@code 127.0.0.1} loopback bridge coexistence.
     */
    public static ObdBrakeClient createForTest(
            PairingStore store,
            InputStream serverToClientIn,
            OutputStream clientToServerOut,
            Closeable closeable,
            int fallbackPort) throws IOException {
        ObdBrakeClient client = new ObdBrakeClient(store, true);
        client.bridgePort = fallbackPort;
        if (serverToClientIn != null && clientToServerOut != null) {
            client.bleSession = Ble.attach(serverToClientIn, clientToServerOut, closeable, client.bleListener);
            client.bleBridgeReady = true;
        }
        return client;
    }

    public long monotonicMs() {
        return Math.max(1L, (System.nanoTime() - monoOriginNano) / 1_000_000L);
    }

    public void setDiagnosticLogger(DiagnosticLogger logger) {
        this.diagnosticLogger = logger;
    }

    private void emitDiagnostic(String message) {
        DiagnosticLogger logger = this.diagnosticLogger;
        if (logger == null || message == null || message.isEmpty()) return;
        long nowMono = monotonicMs();
        synchronized (diagnosticLock) {
            if (message.equals(lastDiagnosticMsg) && (nowMono - lastDiagnosticMonoMs) < 30000L) {
                return;
            }
            lastDiagnosticMsg = message;
            lastDiagnosticMonoMs = nowMono;
        }
        try {
            logger.onDiagnostic(nowMono, message);
        } catch (Throwable ignored) {}
    }

    private void wakeCoordinator() {
        synchronized (coordinatorWaitLock) {
            coordinatorWaitLock.notifyAll();
        }
    }

    private void waitCoordinator(long maxWaitMs) {
        if (maxWaitMs <= 0L || stopped.get()) return;
        synchronized (coordinatorWaitLock) {
            try {
                coordinatorWaitLock.wait(maxWaitMs);
            } catch (InterruptedException ie) {
                Thread.currentThread().interrupt();
            }
        }
    }

    public void addListener(Listener l) {
        if (l != null && !listeners.contains(l)) {
            listeners.add(l);
        }
    }

    public void removeListener(Listener l) {
        listeners.remove(l);
    }

    private void notifyListeners() {
        for (int i = 0; i < listeners.size(); i++) {
            try {
                listeners.get(i).onObdStateChanged();
            } catch (Throwable ignored) {}
        }
    }

    public void setVehiclePowerOn(boolean powerOn) {
        boolean prev = this.vehiclePowerOn;
        this.vehiclePowerOn = powerOn;
        if (prev != powerOn) {
            if (powerOn) {
                resetBleRetryState();
            } else if (testMode && !manualScanActive) {
                disconnectActiveTransports("Standby (vehicle off — BLE paused)", true);
            }
            wakeCoordinator();
        }
    }

    public boolean isVehiclePowerOn() {
        return vehiclePowerOn;
    }

    public void setInParkAtRest(boolean inParkAtRest) {
        boolean prev = this.inParkAtRest;
        this.inParkAtRest = inParkAtRest;
        if (!inParkAtRest && !this.coldBootParkGateReleased) {
            this.coldBootParkGateReleased = true;
            wakeCoordinator();
        } else if (prev != inParkAtRest) {
            wakeCoordinator();
        }
    }

    public boolean isInParkAtRest() {
        return inParkAtRest;
    }

    public void setUiFocused(boolean focused) {
        boolean prev = this.uiFocused;
        this.uiFocused = focused;
        if (focused && !this.coldBootParkGateReleased) {
            this.coldBootParkGateReleased = true;
            wakeCoordinator();
        } else if (prev != focused) {
            wakeCoordinator();
        }
    }

    public static boolean shouldDeferColdBootInPark(
            long bootElapsedMs,
            boolean gateAlreadyReleased,
            boolean inParkAtRest,
            boolean uiFocused,
            boolean manualActionActive) {
        if (gateAlreadyReleased || !inParkAtRest || uiFocused || manualActionActive) {
            return false;
        }
        return bootElapsedMs >= 0L && bootElapsedMs < COLD_BOOT_PARK_DEFER_MS;
    }

    long currentBootElapsedMs() {
        long ov = testBootElapsedOverrideMs;
        if (ov != Long.MIN_VALUE) {
            return ov;
        }
        if (SYSTEM_ELAPSED_METHOD != null) {
            try {
                Object v = SYSTEM_ELAPSED_METHOD.invoke(null);
                if (v instanceof Long) {
                    return ((Long) v).longValue();
                }
            } catch (Throwable ignored) {
            }
        }
        return -1L;
    }

    boolean isColdBootParkDeferredNow() {
        long bootEl = currentBootElapsedMs();
        if (bootEl >= COLD_BOOT_PARK_DEFER_MS) {
            coldBootParkGateReleased = true;
            return false;
        }
        boolean deferred = shouldDeferColdBootInPark(
                bootEl,
                coldBootParkGateReleased,
                inParkAtRest,
                uiFocused,
                manualScanActive || manualConnectOverride);
        if (!deferred && bootEl >= 0L) {
            coldBootParkGateReleased = true;
        }
        return deferred;
    }

    void configureColdBootForTest(long bootElapsedMs, boolean inParkAtRest) {
        this.testBootElapsedOverrideMs = bootElapsedMs;
        this.inParkAtRest = inParkAtRest;
        this.uiFocused = false;
        this.manualConnectOverride = false;
        this.coldBootParkGateReleased = false;
        if (isColdBootParkDeferredNow() && !STATUS_COLD_BOOT_PARK.equals(statusSummary)) {
            statusSummary = STATUS_COLD_BOOT_PARK;
        }
    }

    void setBootElapsedOverrideForTest(long bootElapsedMs) {
        this.testBootElapsedOverrideMs = bootElapsedMs;
        isColdBootParkDeferredNow();
    }

    void setBluetoothStateOverrideForTest(int btState, long nowMonoMs) {
        this.testBtStateOverride = btState;
        updateBluetoothStateSettleRemainingMs(btState, currentBootElapsedMs(), nowMonoMs);
    }

    static int readBluetoothAdapterStateQuiet() {
        try {
            Class<?> cls = Class.forName("android.bluetooth.BluetoothAdapter");
            Object adapter = cls.getMethod("getDefaultAdapter").invoke(null);
            if (adapter == null) return 12;
            Object stObj = cls.getMethod("getState").invoke(adapter);
            if (stObj instanceof Integer) {
                return ((Integer) stObj).intValue();
            }
            Object enObj = cls.getMethod("isEnabled").invoke(adapter);
            if (enObj instanceof Boolean && !((Boolean) enObj).booleanValue()) {
                return 10;
            }
        } catch (Throwable ignored) {
        }
        return 12;
    }

    int currentBluetoothAdapterState() {
        int ov = testBtStateOverride;
        return ov != Integer.MIN_VALUE ? ov : readBluetoothAdapterStateQuiet();
    }

    static boolean isBluetoothAdapterOffQuiet() {
        return readBluetoothAdapterStateQuiet() != 12;
    }

    long updateBluetoothStateSettleRemainingMs(int btState, long bootElapsedMs, long nowMonoMs) {
        if (btState != 12) {
            sawBtNotOn = true;
            btStateOnSinceMonoMs = 0L;
            return -1L;
        }
        long onSince = btStateOnSinceMonoMs;
        if (onSince <= 0L) {
            if (sawBtNotOn || (bootElapsedMs >= 0L && bootElapsedMs < 15_000L)) {
                onSince = Math.max(1L, nowMonoMs);
            } else {
                onSince = Math.max(1L, nowMonoMs - BT_ON_SETTLE_MS);
            }
            btStateOnSinceMonoMs = onSince;
        }
        long elapsedOn = Math.max(0L, nowMonoMs - onSince);
        return elapsedOn >= BT_ON_SETTLE_MS ? 0L : (BT_ON_SETTLE_MS - elapsedOn);
    }

    long btSettleRemainingNowMs(long nowMonoMs) {
        if (testMode && testBtStateOverride == Integer.MIN_VALUE) {
            return 0L;
        }
        int st = currentBluetoothAdapterState();
        return updateBluetoothStateSettleRemainingMs(st, currentBootElapsedMs(), nowMonoMs);
    }

    public void applyConfig(IndicatorConfig cfg) {
        if (cfg == null) return;
        boolean wantEnabled = (cfg.obdMode != IndicatorConfig.ObdMode.DISABLED);
        int wantPort = cfg.bridgePort;
        boolean changed = (wantEnabled != this.enabled) || (wantPort != this.bridgePort);
        this.enabled = wantEnabled;
        this.bridgePort = wantPort;
        this.auxTelemetryEnabled = cfg.obdAuxTelemetry;
        if (!cfg.obdAuxTelemetry) {
            this.latestAuxSnapshot = Elm327BrakeProtocol.ObdAuxSnapshot.empty();
        }
        if (!wantEnabled) {
            this.latestAuxSnapshot = Elm327BrakeProtocol.ObdAuxSnapshot.empty();
            runAsyncOrInline(new Runnable() {
                @Override
                public void run() {
                    disconnectActiveTransports("OBD disabled in settings", true);
                }
            });
        } else if (changed && !testMode) {
            requestReconnect();
        }
    }

    public BrakeEvaluator.ObdSample currentSample() {
        return enabled ? latestSample : BrakeEvaluator.ObdSample.disconnected();
    }

    public Elm327BrakeProtocol.ObdAuxSnapshot getLatestAuxSnapshot() {
        return (enabled && auxTelemetryEnabled)
                ? latestAuxSnapshot
                : Elm327BrakeProtocol.ObdAuxSnapshot.empty();
    }

    public boolean isAuxTelemetryEnabled() {
        return enabled && auxTelemetryEnabled;
    }

    public void updateAuxVehicleSpeed(float speedKmh) {
        this.auxContextSpeedKmh = Float.isNaN(speedKmh) || speedKmh < 0.0f ? 0.0f : speedKmh;
    }

    void configureAuxTelemetryForTest(
            boolean enabledFlag,
            int bridgeMaxReads,
            int minPollsBetween,
            long minGapMs,
            long edgeQuietMs,
            long bmsIntervalMs,
            long iebIntervalMs,
            long imuIntervalMs) {
        this.auxTelemetryEnabled = enabledFlag;
        this.testBridgeMaxReads = Math.max(1, bridgeMaxReads);
        this.testAuxMinPollsBetween = Math.max(1, minPollsBetween);
        this.testAuxMinGapMs = Math.max(0L, minGapMs);
        this.testAuxEdgeQuietMs = Math.max(0L, edgeQuietMs);
        this.testAuxBmsIntervalMs = bmsIntervalMs;
        this.testAuxIebIntervalMs = iebIntervalMs;
        this.testAuxImuIntervalMs = imuIntervalMs;
        this.latestAuxSnapshot = Elm327BrakeProtocol.ObdAuxSnapshot.empty();
    }

    public String getStatusSummary() {
        return enabled ? statusSummary : "OBD disabled";
    }

    public float getPollHz() {
        return enabled ? pollHz : 0.0f;
    }

    public boolean isBleBridgeReady() {
        return bleBridgeReady;
    }

    public boolean isBleScanning() {
        return bleScanning;
    }

    public String getPairedMac() {
        return pairedMac;
    }

    public String getPairedName() {
        return pairedName;
    }

    public boolean isConnectedForProbe() {
        if (!enabled || stopped.get()) {
            return false;
        }
        if (bleConnected && bleBinding != null && bleSession != null && bleSession.isOpen()) {
            return true;
        }
        Socket sock = activeBridgeSocket;
        return bridgeConnected && sock != null && !sock.isClosed();
    }

    public boolean isProbeRunning() {
        return probeRunning;
    }

    /**
     * Runs a read-only UDS {@code 0x22} probe exclusively on the active BLE or {@code 127.0.0.1}
     * bridge poll thread, pausing {@code 22BC06} polling cleanly with zero GATT/socket interleaving
     * and unconditionally restoring {@code ATST19 / ATSH770 / ATCRA778} before resuming.
     *
     * @return true if the probe task was picked up and executed; false if OBD was disconnected,
     *         another probe was already running, or the poll loop did not acquire within timeout.
     */
    public boolean runExclusiveProbe(ProbeTask task, long acquireTimeoutMs) {
        if (task == null || !isConnectedForProbe()) {
            return false;
        }
        ProbeJob job = new ProbeJob(task);
        synchronized (probeLock) {
            if (activeProbeJob != null) {
                return false;
            }
            activeProbeJob = job;
            probeLock.notifyAll();
            long acquireDeadline = System.currentTimeMillis() + Math.max(400L, acquireTimeoutMs);
            while (!job.done) {
                if (!job.started) {
                    long rem = acquireDeadline - System.currentTimeMillis();
                    if (rem <= 0L || !isConnectedForProbe()) {
                        if (activeProbeJob == job) {
                            activeProbeJob = null;
                        }
                        return false;
                    }
                    try {
                        probeLock.wait(Math.min(rem, 250L));
                    } catch (InterruptedException ie) {
                        Thread.currentThread().interrupt();
                        if (activeProbeJob == job && !job.started) {
                            activeProbeJob = null;
                            return false;
                        }
                    }
                } else {
                    try {
                        probeLock.wait(500L);
                    } catch (InterruptedException ie) {
                        Thread.currentThread().interrupt();
                    }
                }
            }
            return job.started;
        }
    }

    /**
     * Test-only helper: pre-queues a probe task before calling {@link #tryRunLoopbackBridgeSession(int)}
     * so host-JVM unit tests can verify exclusive probe execution + {@code 770/778} restoration deterministically.
     */
    void queuePendingProbeForTest(ProbeTask task) {
        synchronized (probeLock) {
            activeProbeJob = task == null ? null : new ProbeJob(task);
            probeLock.notifyAll();
        }
    }

    private void wakeProbeWaiters() {
        synchronized (probeLock) {
            probeLock.notifyAll();
        }
    }

    private void sleepUnlessProbeQueued(long maxWaitMs) {
        if (maxWaitMs <= 0L || stopped.get()) return;
        long deadline = System.currentTimeMillis() + maxWaitMs;
        synchronized (probeLock) {
            while (activeProbeJob == null && !stopped.get() && enabled) {
                long rem = deadline - System.currentTimeMillis();
                if (rem <= 0L) break;
                try {
                    probeLock.wait(rem);
                } catch (InterruptedException ie) {
                    Thread.currentThread().interrupt();
                    break;
                }
            }
        }
    }

    public List<DiscoveredDevice> getDiscoveredDevices() {
        List<DiscoveredDevice> list;
        synchronized (discovered) {
            list = new ArrayList<DiscoveredDevice>(discovered.values());
        }
        final String currentPaired = pairedMac;
        Collections.sort(list, new Comparator<DiscoveredDevice>() {
            @Override
            public int compare(DiscoveredDevice a, DiscoveredDevice b) {
                int rankDiff = discoveryPriorityRank(a) - discoveryPriorityRank(b);
                if (rankDiff != 0) return rankDiff;
                boolean aPaired = !currentPaired.isEmpty() && currentPaired.equalsIgnoreCase(a.mac);
                boolean bPaired = !currentPaired.isEmpty() && currentPaired.equalsIgnoreCase(b.mac);
                if (aPaired != bPaired) return aPaired ? -1 : 1;
                if (a.rssi != b.rssi) return (b.rssi > a.rssi) ? 1 : -1;
                return a.mac.compareTo(b.mac);
            }
        });
        return list;
    }

    private static int discoveryPriorityRank(DiscoveredDevice d) {
        if (d == null || d.likelyBvm02) return 3;
        if (Elm327BrakeProtocol.isKnownObdAdapterName(d.name)) return 0;
        if (d.likelyObd) return 1;
        return 2;
    }

    boolean isBleGattRejectedForTest() {
        return bleGattRejected;
    }

    boolean canAttemptDirectBleNowForTest() {
        return canAttemptDirectBleAtMonoForTest(monotonicMs());
    }

    boolean canAttemptDirectBleAtMonoForTest(long nowMonoMs) {
        Ble s = bleSession;
        long btRem = btSettleRemainingNowMs(nowMonoMs);
        return s != null
                && s.isOpen()
                && !pairedMac.isEmpty()
                && !bleGattRejected
                && !bleScanning
                && !manualScanActive
                && vehiclePowerOn
                && !isColdBootParkDeferredNow()
                && btRem == 0L
                && System.currentTimeMillis() >= nextBleReconnectMs;
    }

    public Ble getBleSessionForTest() {
        return bleSession;
    }

    public void startBleScan() {
        if (!enabled) return;
        synchronized (discovered) {
            discovered.clear();
        }
        manualConnectOverride = true;
        coldBootParkGateReleased = true;
        manualScanActive = true;
        bleScanning = true;
        final int gen = ++scanGeneration;
        statusSummary = "Scanning BLE via @hmgapi-ble...";
        notifyListeners();

        runAsyncOrInline(new Runnable() {
            @Override
            public void run() {
                Ble s = ensureBleSessionOpen();
                if (s != null) {
                    s.startScan();
                } else {
                    manualScanActive = false;
                    bleScanning = false;
                    statusSummary = "@hmgapi-ble unavailable (check Bluetooth & HMG-API)";
                    emitDiagnostic(statusSummary);
                    notifyListeners();
                }
            }
        });

        if (!testMode) {
            Thread autoStop = new Thread("BrakeObdScanStop") {
                @Override
                public void run() {
                    sleepQuiet(15000L);
                    if (!stopped.get() && (bleScanning || manualScanActive) && scanGeneration == gen) {
                        stopBleScan();
                    }
                }
            };
            autoStop.setDaemon(true);
            autoStop.start();
        }
    }

    public void stopBleScan() {
        final boolean wasManual = manualScanActive;
        manualScanActive = false;
        scanGeneration++;
        runAsyncOrInline(new Runnable() {
            @Override
            public void run() {
                Ble s = bleSession;
                if (s != null && s.isOpen()) {
                    s.stopScan();
                }
                bleScanning = false;
                if (!bleConnected && !bleConnecting && !bridgeConnected && enabled) {
                    int totalFound;
                    boolean pairedSeen = false;
                    synchronized (discovered) {
                        totalFound = discovered.size();
                        if (!pairedMac.isEmpty() && discovered.containsKey(pairedMac)) {
                            pairedSeen = true;
                        }
                    }
                    if (pairedMac.isEmpty()) {
                        statusSummary = "BLE scan complete (" + totalFound + " found; tap Pair)";
                    } else if (pairedSeen) {
                        nextBleReconnectMs = 0L;
                        statusSummary = "BLE scan found " + shortName(pairedName, pairedMac) + "; connecting...";
                    } else {
                        statusSummary = "BLE scan: " + shortName(pairedName, pairedMac)
                                + " not advertising (" + totalFound + " other BLE seen)";
                    }
                    if (wasManual) {
                        emitDiagnostic(statusSummary);
                    }
                }
                wakeCoordinator();
                notifyListeners();
            }
        });
    }

    public boolean pairAdapter(String mac, String name, final int addrType) {
        if (mac == null || mac.trim().isEmpty()) return false;
        final String cleanMac = safeUpper(mac);
        if (Elm327BrakeProtocol.isLikelyBvm02Device(name) || knownBvm02Macs.contains(cleanMac)) {
            knownBvm02Macs.add(cleanMac);
            statusSummary = "Refused BVM02 battery sensor (safety guard)";
            notifyListeners();
            return false;
        }
        final String cleanName = (name == null || name.trim().isEmpty()) ? "BLE OBD-II" : name.trim();
        final String prevMac = this.pairedMac;

        closeBridgeSocketQuiet();
        this.pairedMac = cleanMac;
        this.pairedName = cleanName;
        this.pairedAddrType = addrType;
        if (store != null) {
            store.save(cleanMac, cleanName, addrType);
        }
        manualConnectOverride = true;
        coldBootParkGateReleased = true;
        resetBleRetryState();
        manualScanActive = false;
        scanGeneration++;
        bleScanning = false;

        runAsyncOrInline(new Runnable() {
            @Override
            public void run() {
                Ble s = ensureBleSessionOpen();
                if (s != null) {
                    if (!prevMac.isEmpty() && !prevMac.equals(cleanMac)) {
                        s.disconnectDevice(prevMac);
                    }
                    s.stopScan();
                    if (enabled && (testMode || !probeActiveLoopbackBridge(bridgePort))) {
                        bleConnecting = true;
                        bleConnectStartedMs = System.currentTimeMillis();
                        statusSummary = "Connecting @hmgapi-ble (" + shortName(cleanName, cleanMac) + ")...";
                        s.connectDevice(cleanMac, addrType, null);
                    }
                }
                wakeCoordinator();
                notifyListeners();
            }
        });
        notifyListeners();
        return true;
    }

    public void unpairAdapter() {
        final String oldMac = pairedMac;
        pairedMac = "";
        pairedName = "";
        pairedAddrType = -1;
        if (store != null) {
            store.clear();
        }
        manualScanActive = false;
        resetBleRetryState();
        bleConnected = false;
        bleConnecting = false;
        bleBinding = null;
        if (!bridgeConnected) {
            latestSample = BrakeEvaluator.ObdSample.disconnected();
            latestAuxSnapshot = Elm327BrakeProtocol.ObdAuxSnapshot.empty();
            statusSummary = "Unpaired (127.0.0.1:" + bridgePort + " bridge active if running)";
        }
        runAsyncOrInline(new Runnable() {
            @Override
            public void run() {
                Ble s = bleSession;
                if (!oldMac.isEmpty() && s != null && s.isOpen()) {
                    suppressNextDisconnectBackoff = true;
                    s.disconnectDevice(oldMac);
                }
                wakeCoordinator();
                notifyListeners();
            }
        });
        notifyListeners();
    }

    public void requestReconnect() {
        manualConnectOverride = true;
        coldBootParkGateReleased = true;
        manualScanActive = false;
        scanGeneration++;
        resetBleRetryState();
        forceWakeScanOnNextConnect = true;
        bridgeRetryAfterMs = 0L;
        closeBridgeSocketQuiet();
        final String targetMac = pairedMac;
        final int targetAddrType = pairedAddrType;
        runAsyncOrInline(new Runnable() {
            @Override
            public void run() {
                if (testMode) {
                    Ble s = bleSession;
                    if (!targetMac.isEmpty() && s != null && s.isOpen()) {
                        bleConnected = false;
                        bleConnecting = false;
                        suppressNextDisconnectBackoff = true;
                        s.disconnectDevice(targetMac);
                        if (enabled) {
                            bleConnecting = true;
                            bleConnectStartedMs = System.currentTimeMillis();
                            statusSummary = "Reconnecting @hmgapi-ble...";
                            s.connectDevice(targetMac, targetAddrType, null);
                        }
                    }
                } else {
                    recycleBleSession();
                    if (enabled) {
                        statusSummary = targetMac.isEmpty()
                                ? ("Reconnecting (127.0.0.1:" + bridgePort + ")...")
                                : ("Reconnecting @hmgapi-ble (" + shortName(pairedName, targetMac) + ")...");
                    }
                    wakeCoordinator();
                }
                notifyListeners();
            }
        });
        notifyListeners();
    }

    public void close() {
        if (!stopped.compareAndSet(false, true)) return;
        wakeCoordinator();
        disconnectActiveTransports("Stopped", true);
        cmdExecutor.shutdownNow();
    }

    private void runAsyncOrInline(Runnable task) {
        if (testMode) {
            task.run();
        } else if (!stopped.get()) {
            try {
                cmdExecutor.execute(task);
            } catch (Throwable ignored) {}
        }
    }

    private void disconnectActiveTransports(String status, boolean closeBleSession) {
        closeBridgeSocketQuiet();
        Ble s = bleSession;
        if (s != null) {
            if (!pairedMac.isEmpty() && s.isOpen()) {
                s.disconnectDevice(pairedMac);
            }
            if (closeBleSession) {
                bleSession = null;
                bleBridgeReady = false;
                s.close();
            }
        }
        manualScanActive = false;
        bleConnected = false;
        bleConnecting = false;
        bleScanning = false;
        bleBinding = null;
        pollHz = 0.0f;
        latestSample = BrakeEvaluator.ObdSample.disconnected();
        latestAuxSnapshot = Elm327BrakeProtocol.ObdAuxSnapshot.empty();
        statusSummary = status;
        synchronized (blePromptLock) {
            blePromptLock.notifyAll();
        }
        synchronized (notifyReadyLock) {
            notifyReadyLock.notifyAll();
        }
        notifyListeners();
    }

    private void resetBleRetryState() {
        bleGattRejected = false;
        bleServiceFilter = null;
        pendingTargetedSvcRetry = false;
        bleTimeoutStreak = 0;
        lastWakeScanStreak = 0;
        lastRecycledStreak = 0;
        loggedWakeMissInOutage = false;
        nextBleReconnectMs = 0L;
        synchronized (triedServiceOverrides) {
            triedServiceOverrides.clear();
        }
    }

    int effectiveConnectAddrType() {
        return (bleTimeoutStreak >= 1) ? -1 : pairedAddrType;
    }

    void recycleBleSession() {
        synchronized (sessionOpenLock) {
            Ble existing = bleSession;
            bleSession = null;
            bleBridgeReady = false;
            bleScanning = false;
            bleConnected = false;
            bleConnecting = false;
            if (existing != null) {
                existing.close();
            }
        }
    }

    boolean performWakeScanBeforeConnect(Ble s, long maxWaitMs) {
        if (s == null || !s.isOpen() || pairedMac.isEmpty()) return false;
        long startMs = System.currentTimeMillis();
        statusSummary = "Waking BLE adapter (" + shortName(pairedName, pairedMac) + ")...";
        notifyListeners();
        s.startScan();
        long deadline = startMs + Math.max(100L, maxWaitMs);
        boolean seen = false;
        synchronized (pairedAdvLock) {
            while (!stopped.get() && enabled && s.isOpen()) {
                if (lastPairedAdvMs >= startMs) {
                    seen = true;
                    break;
                }
                long rem = deadline - System.currentTimeMillis();
                if (rem <= 0L) break;
                try {
                    pairedAdvLock.wait(rem);
                } catch (InterruptedException ie) {
                    Thread.currentThread().interrupt();
                    break;
                }
            }
        }
        if (s.isOpen()) {
            s.stopScan();
        }
        bleScanning = false;
        sleepQuiet(60L);
        return seen;
    }

    private Ble ensureBleSessionOpen() {
        Ble existing = bleSession;
        if (existing != null && existing.isOpen()) {
            bleBridgeReady = true;
            return existing;
        }
        if (testMode || stopped.get() || !enabled) {
            return existing;
        }
        if (!vehiclePowerOn && !manualScanActive) {
            return null;
        }
        if (!manualScanActive && !manualConnectOverride && isColdBootParkDeferredNow()) {
            return null;
        }
        long btRem = btSettleRemainingNowMs(monotonicMs());
        if (btRem < 0L) {
            return null;
        }
        if (btRem > 0L) {
            if (!manualScanActive && !manualConnectOverride) {
                return null;
            }
            sleepQuiet(Math.min(btRem, BT_ON_SETTLE_MS));
            if (btSettleRemainingNowMs(monotonicMs()) < 0L) {
                return null;
            }
        }
        synchronized (sessionOpenLock) {
            existing = bleSession;
            if (existing != null && existing.isOpen()) {
                bleBridgeReady = true;
                return existing;
            }
            try {
                Ble opened = Ble.connect(bleListener);
                this.bleSession = opened;
                this.bleBridgeReady = true;
                return opened;
            } catch (IOException e) {
                this.bleSession = null;
                this.bleBridgeReady = false;
                return null;
            }
        }
    }

    private void startCoordinatorLoop() {
        Thread worker = new Thread("BrakeObdCoordinator") {
            @Override
            public void run() {
                coordinatorLoop();
            }
        };
        worker.setDaemon(true);
        worker.start();
    }

    /**
     * Master connection & coexistence state machine:
     *  1. If {@code obd-gen5w}'s {@code 127.0.0.1:<bridgePort>} ELM327 TCP bridge is listening
     *     and answers {@code ATI}, poll via {@code 127.0.0.1:<bridgePort>} so {@code obd-gen5w}
     *     arbitrates ELM327 {@code ATSH} CAN headers without GATT write interleaving.
     *  2. Otherwise connect directly to the paired BLE OBD-II adapter via HMG-API's built-in
     *     {@code @hmgapi-ble} central ({@link Ble}).
     */
    private void coordinatorLoop() {
        while (!stopped.get()) {
            if (!enabled) {
                waitCoordinator(1000L);
                continue;
            }

            if (!vehiclePowerOn && !manualScanActive) {
                if (bleSession != null || bridgeConnected || bleConnected || bleConnecting) {
                    disconnectActiveTransports("Standby (vehicle off — BLE paused)", true);
                } else if (!"Standby (vehicle off — BLE paused)".equals(statusSummary)) {
                    statusSummary = "Standby (vehicle off — BLE paused)";
                    notifyListeners();
                }
                waitCoordinator(2500L);
                continue;
            }

            if (!testMode && !manualScanActive && isColdBootParkDeferredNow()) {
                if (!STATUS_COLD_BOOT_PARK.equals(statusSummary)) {
                    statusSummary = STATUS_COLD_BOOT_PARK;
                    notifyListeners();
                }
                long bootEl = Math.max(0L, currentBootElapsedMs());
                long waitMs = Math.max(250L, Math.min(2500L, COLD_BOOT_PARK_DEFER_MS - bootEl));
                waitCoordinator(waitMs);
                continue;
            }

            if (!testMode && !manualScanActive) {
                long btRem = btSettleRemainingNowMs(monotonicMs());
                if (btRem < 0L) {
                    if (bleSession != null || bleConnected || bleConnecting) {
                        recycleBleSession();
                    }
                    if (!"Standby (Bluetooth off)".equals(statusSummary)) {
                        statusSummary = "Standby (Bluetooth off)";
                        notifyListeners();
                    }
                    waitCoordinator(1000L);
                    continue;
                }
                if (btRem > 0L) {
                    if (!STATUS_BT_SETTLING.equals(statusSummary)) {
                        statusSummary = STATUS_BT_SETTLING;
                        notifyListeners();
                    }
                    waitCoordinator(Math.max(100L, Math.min(2500L, btRem)));
                    continue;
                }
            }

            // Priority 1: Active @hmgapi-ble GATT session
            if (bleConnected && bleBinding != null) {
                runBlePollSession();
                continue;
            }

            long now = System.currentTimeMillis();

            // Safety watchdog if a BLE connect request never received a terminal callback
            if (bleConnecting && bleConnectStartedMs > 0L && now - bleConnectStartedMs > 18000L) {
                bleConnecting = false;
                bleTimeoutStreak++;
                Ble cur = bleSession;
                if (cur != null && cur.isOpen() && !pairedMac.isEmpty()) {
                    suppressNextDisconnectBackoff = true;
                    cur.disconnectDevice(pairedMac);
                }
                nextBleReconnectMs = now + 1500L;
                emitDiagnostic("OBD BLE connect watchdog reset (streak=" + bleTimeoutStreak + ")");
            }

            // Priority 2: Coexistence check — yield to obd-gen5w's 127.0.0.1:<bridgePort> if active
            if (!bleScanning && !manualScanActive && !bleConnecting && now >= bridgeRetryAfterMs) {
                boolean ranBridge = tryRunLoopbackBridgeSession(bridgePort);
                if (ranBridge) {
                    nextBleReconnectMs = 0L;
                    continue;
                }
            }

            // Recycle @hmgapi-ble stream after every 3 consecutive connection failures
            if (!testMode
                    && bleTimeoutStreak >= 3
                    && (bleTimeoutStreak % 3 == 0)
                    && lastRecycledStreak != bleTimeoutStreak
                    && !bleScanning
                    && !manualScanActive
                    && !bleConnecting
                    && now >= nextBleReconnectMs) {
                lastRecycledStreak = bleTimeoutStreak;
                recycleBleSession();
            }

            // Priority 3: Direct BLE via HMG-API's @hmgapi-ble central
            Ble s = (!pairedMac.isEmpty() || bleScanning || manualScanActive) ? ensureBleSessionOpen() : bleSession;
            if (s == null && !pairedMac.isEmpty() && !testMode) {
                statusSummary = "@hmgapi-ble unavailable (waiting for Bluetooth/HMG-API)";
                emitDiagnostic("@hmgapi-ble socket unavailable");
                notifyListeners();
                waitCoordinator(2500L);
                continue;
            }

            boolean canTryDirectBle = s != null
                    && s.isOpen()
                    && !pairedMac.isEmpty()
                    && !bleGattRejected
                    && !bleScanning
                    && !manualScanActive
                    && vehiclePowerOn
                    && now >= nextBleReconnectMs;

            if (canTryDirectBle) {
                if (!bleConnecting) {
                    if (!testMode
                            && (forceWakeScanOnNextConnect
                                    || (bleTimeoutStreak >= 1 && lastWakeScanStreak != bleTimeoutStreak))) {
                        forceWakeScanOnNextConnect = false;
                        lastWakeScanStreak = bleTimeoutStreak;
                        boolean seen = performWakeScanBeforeConnect(s, 2000L);
                        if (!seen && bleTimeoutStreak >= 2 && !loggedWakeMissInOutage) {
                            loggedWakeMissInOutage = true;
                            emitDiagnostic("OBD BLE wake-scan: "
                                    + shortName(pairedName, pairedMac) + " not advertising");
                        }
                        if (!s.isOpen() || !enabled || !vehiclePowerOn || stopped.get() || manualScanActive) {
                            continue;
                        }
                    }
                    bleConnecting = true;
                    bleConnectStartedMs = System.currentTimeMillis();
                    statusSummary = "Connecting @hmgapi-ble (" + shortName(pairedName, pairedMac) + ")...";
                    s.connectDevice(pairedMac, effectiveConnectAddrType(), bleServiceFilter);
                    notifyListeners();
                }
                waitCoordinator(400L);
                continue;
            }

            if (!bleConnected && !bleConnecting && !bridgeConnected && !bleScanning && !manualScanActive) {
                if (pairedMac.isEmpty()) {
                    statusSummary = bleBridgeReady
                            ? "Unpaired (Scan BLE or run 127.0.0.1:" + bridgePort + ")"
                            : "Scan BLE (@hmgapi-ble) or run 127.0.0.1:" + bridgePort;
                }
                notifyListeners();
            }
            waitCoordinator(2500L);
        }
    }

    // ================= DIRECT @HMGAPI-BLE POLLING =================

    private void runBlePollSession() {
        Elm327BrakeProtocol.GattBinding initial = bleBinding;
        Ble s = bleSession;
        if (initial == null || s == null || !s.isOpen()) return;

        awaitNotifyReady(initial.notifyUuid, 2200L);
        sleepQuiet(100L);

        String ver = probeBleCandidate(initial);
        List<Elm327BrakeProtocol.GattBinding> all = bleCandidates;
        if ((ver == null || ver.isEmpty()) && all != null && all.size() > 1) {
            Map<String, Integer> charProps;
            synchronized (discoveredCharsByMac) {
                charProps = discoveredCharsByMac.get(pairedMac);
            }
            for (int i = 1; i < all.size() && bleConnected && enabled && vehiclePowerOn && !stopped.get(); i++) {
                Elm327BrakeProtocol.GattBinding next = all.get(i);
                synchronized (notifyReadyLock) {
                    lastNotifyReadyUuid = "";
                }
                enableCharacteristicStream(s, pairedMac, next.notifyUuid, charProps);
                awaitNotifyReady(next.notifyUuid, 2000L);
                sleepQuiet(80L);
                ver = probeBleCandidate(next);
                if (ver != null && !ver.isEmpty()) {
                    break;
                }
            }
        }

        for (int i = 0; i < Elm327BrakeProtocol.IGMP_INIT_COMMANDS.length && bleConnected && enabled && vehiclePowerOn; i++) {
            sendBleCommandBlocking(Elm327BrakeProtocol.IGMP_INIT_COMMANDS[i], 900L);
        }

        int noDataStreak = 0;
        int promptTimeoutStreak = 0;
        int cmdsInWindow = 0;
        long windowStartMs = System.currentTimeMillis();
        long lastBridgeProbeMs = windowStartMs;
        final AuxPollState auxState = new AuxPollState();
        final AuxTransport bleAuxTransport = new AuxTransport() {
            @Override
            public String sendAuxCommand(String cmd, long timeoutMs) {
                return sendBleAuxCommandBlocking(cmd, timeoutMs);
            }
        };

        while (bleConnected && bleBinding != null && enabled && vehiclePowerOn && !stopped.get()) {
            if (maybeRunPendingProbeOnBle()) {
                noDataStreak = 0;
                promptTimeoutStreak = 0;
                continue;
            }
            long nowCheck = System.currentTimeMillis();
            if (!testMode && nowCheck - lastBridgeProbeMs >= 10000L && nowCheck >= bridgeRetryAfterMs) {
                lastBridgeProbeMs = nowCheck;
                if (probeActiveLoopbackBridge(bridgePort)) {
                    statusSummary = "Yielding to active 127.0.0.1:" + bridgePort + " bridge...";
                    bleConnected = false;
                    s.disconnectDevice(pairedMac);
                    notifyListeners();
                    break;
                }
            }

            String raw = sendBleCommandBlocking(Elm327BrakeProtocol.CMD_IGMP_BRAKE_LAMP, 550L);
            cmdsInWindow++;
            long nowWall = System.currentTimeMillis();
            if (nowWall - windowStartMs >= 1500L) {
                pollHz = (cmdsInWindow * 1000.0f) / (float) (nowWall - windowStartMs);
                cmdsInWindow = 0;
                windowStartMs = nowWall;
            }

            if (raw == null) {
                promptTimeoutStreak++;
                if (promptTimeoutStreak >= 3) {
                    statusSummary = "BLE adapter stalled; cycling link...";
                    bleConnected = false;
                    s.disconnectDevice(pairedMac);
                    nextBleReconnectMs = System.currentTimeMillis() + 2000L;
                    break;
                }
                continue;
            }
            promptTimeoutStreak = 0;

            Elm327BrakeProtocol.IgmpBrakeReading reading = Elm327BrakeProtocol.decodeIgmpBrakeResponse(raw);
            if (reading != null) {
                noDataStreak = 0;
                long sampleMono = monotonicMs();
                auxState.onPrimaryBrakeLampRead(reading.brakeLampLit, sampleMono);
                latestSample = new BrakeEvaluator.ObdSample(
                        true,
                        "BLE",
                        sampleMono,
                        reading.rawCode,
                        reading.brakeLampLit,
                        reading.pedalBit);
                statusSummary = "BLE @hmgapi-ble (" + shortName(pairedName, pairedMac) + ")";
                boolean polledAux = maybePollOneAuxEcu(auxState, bleAuxTransport, sampleMono);
                notifyListeners();
                if (!polledAux) {
                    sleepUnlessProbeQueued(15L);
                }
            } else {
                noDataStreak++;
                if (noDataStreak >= 3) {
                    // Check ATI so parked IG OFF enters 5s sleep instead of keeping CAN awake
                    String alive = sendBleCommandBlocking("ATI", 1000L);
                    if (alive == null || alive.trim().isEmpty()) {
                        bleConnected = false;
                        s.disconnectDevice(pairedMac);
                        nextBleReconnectMs = System.currentTimeMillis() + 2500L;
                        break;
                    }
                    pollHz = 0.2f;
                    latestSample = BrakeEvaluator.ObdSample.disconnected();
                    latestAuxSnapshot = Elm327BrakeProtocol.ObdAuxSnapshot.empty();
                    statusSummary = "BLE Standby (IG OFF)";
                    notifyListeners();
                    sleepUnlessProbeQueued(5000L);
                } else {
                    sleepUnlessProbeQueued(150L);
                }
            }
        }
        pollHz = 0.0f;
        if (!bridgeConnected) {
            latestSample = BrakeEvaluator.ObdSample.disconnected();
            latestAuxSnapshot = Elm327BrakeProtocol.ObdAuxSnapshot.empty();
        }
        wakeProbeWaiters();
        notifyListeners();
    }

    private boolean maybeRunPendingProbeOnBle() {
        final ProbeJob job;
        synchronized (probeLock) {
            if (activeProbeJob == null || activeProbeJob.started || activeProbeJob.done) {
                return false;
            }
            job = activeProbeJob;
            job.started = true;
        }
        probeRunning = true;
        statusSummary = "OBD UDS Probe (BLE read-only 0x22)...";
        notifyListeners();
        try {
            job.task.run(new ObdUdsDiffProbe.Transport() {
                @Override
                public String sendProbeCommand(String cmd, long timeoutMs) {
                    return sendBleProbeCommandBlocking(cmd, timeoutMs);
                }
            });
        } catch (Throwable ignored) {
        } finally {
            // Always restore IGMP 770 -> 778 fast brake-lamp polling state
            try {
                if (bleConnected && bleBinding != null && enabled && !stopped.get()) {
                    sendBleCommandBlocking("ATST19", 700L);
                    sendBleCommandBlocking("ATSH770", 700L);
                    sendBleCommandBlocking("ATCRA778", 700L);
                }
            } catch (Throwable ignored) {
            }
            probeRunning = false;
            synchronized (probeLock) {
                job.done = true;
                if (activeProbeJob == job) {
                    activeProbeJob = null;
                }
                probeLock.notifyAll();
            }
            notifyListeners();
        }
        return true;
    }

    private String probeBleCandidate(Elm327BrakeProtocol.GattBinding candidate) {
        if (!bleConnected || candidate == null) return null;
        bleBinding = candidate;
        String ver = sendBleCommandBlocking("ATI", 1400L);
        if ((ver == null || ver.isEmpty()) && bleConnected) {
            ver = sendBleCommandBlocking("ATZ", 1800L);
        }
        if ((ver == null || ver.isEmpty()) && candidate.supportsAlternateWriteMode() && bleConnected) {
            bleBinding = candidate.withWriteWithoutResponse(!candidate.writeWithoutResponse);
            ver = sendBleCommandBlocking("ATI", 1400L);
        }
        return ver;
    }

    private static void enableCharacteristicStream(
            Ble ble,
            String mac,
            String notifyUuid,
            Map<String, Integer> charProps) {
        if (ble == null || !ble.isOpen()) return;
        String norm = Elm327BrakeProtocol.normUuid(notifyUuid);
        Integer props = charProps != null ? charProps.get(norm) : null;
        boolean indicateOnly = props != null
                && (props.intValue() & Elm327BrakeProtocol.PROP_NOTIFY) == 0
                && (props.intValue() & Elm327BrakeProtocol.PROP_INDICATE) != 0;
        if (indicateOnly) {
            ble.enableIndications(mac, notifyUuid);
        } else {
            ble.enableNotifications(mac, notifyUuid);
        }
    }

    private void awaitNotifyReady(String notifyUuid, long timeoutMs) {
        String norm = Elm327BrakeProtocol.normUuid(notifyUuid);
        long deadline = System.currentTimeMillis() + Math.max(150L, timeoutMs);
        synchronized (notifyReadyLock) {
            while (bleConnected && !norm.equals(lastNotifyReadyUuid)) {
                long rem = deadline - System.currentTimeMillis();
                if (rem <= 0L) break;
                try {
                    notifyReadyLock.wait(rem);
                } catch (InterruptedException ie) {
                    Thread.currentThread().interrupt();
                    break;
                }
            }
        }
    }

    public String sendBleCommandBlocking(String cmd, long timeoutMs) {
        if (!Elm327BrakeProtocol.isSafeCommand(cmd)) {
            return null;
        }
        return sendBleCommandInternal(cmd, timeoutMs);
    }

    private String sendBleProbeCommandBlocking(String cmd, long timeoutMs) {
        if (!Elm327BrakeProtocol.isSafeProbeCommand(cmd)) {
            return null;
        }
        return sendBleCommandInternal(cmd, timeoutMs);
    }

    private String sendBleAuxCommandBlocking(String cmd, long timeoutMs) {
        if (!Elm327BrakeProtocol.isSafeAuxTelemetryCommand(cmd)) {
            return null;
        }
        return sendBleCommandInternal(cmd, timeoutMs);
    }

    private interface AuxTransport {
        String sendAuxCommand(String cmd, long timeoutMs);
    }

    private static final class AuxPollState {
        int pollsSinceLastAux = 0;
        long lastAuxPollMonoMs = 0L;
        long lastBmsMonoMs = 0L;
        long lastIebMonoMs = 0L;
        long lastImuMonoMs = 0L;
        int bmsFailStreak = 0;
        int iebFailStreak = 0;
        int imuFailStreak = 0;
        boolean hasPrevLampLit = false;
        boolean prevLampLit = false;
        long lastLampEdgeMonoMs = 0L;

        void onPrimaryBrakeLampRead(boolean lampLit, long monoMs) {
            pollsSinceLastAux++;
            if (hasPrevLampLit && lampLit != prevLampLit) {
                lastLampEdgeMonoMs = monoMs;
            }
            hasPrevLampLit = true;
            prevLampLit = lampLit;
        }
    }

    private boolean hasPendingProbe() {
        synchronized (probeLock) {
            return activeProbeJob != null && !activeProbeJob.done;
        }
    }

    /**
     * Interleaves at most ONE strictly allowlisted read-only aux-OBD query ({@code 7E4/220101} BMS,
     * {@code 7D1/220104} IEB, or {@code 730/22F010} ADAS/IMU) between primary {@code 770/22BC06}
     * brake-lamp reads, yielding during brake-lamp transitions, 3-strike disabling unsupported ECUs,
     * and unconditionally restoring {@code ATSH770} + {@code ATCRA778} in {@code finally}.
     */
    private boolean maybePollOneAuxEcu(AuxPollState state, AuxTransport transport, long nowMono) {
        if (!auxTelemetryEnabled || probeRunning || hasPendingProbe() || stopped.get() || !enabled) {
            return false;
        }
        int minPolls = testMode ? testAuxMinPollsBetween : 3;
        long minGapMs = testMode ? testAuxMinGapMs : 650L;
        long edgeQuietMs = testMode ? testAuxEdgeQuietMs : 800L;
        if (state.pollsSinceLastAux < minPolls) {
            return false;
        }
        if (state.lastAuxPollMonoMs > 0L && (nowMono - state.lastAuxPollMonoMs) < minGapMs) {
            return false;
        }
        if (state.lastLampEdgeMonoMs > 0L && (nowMono - state.lastLampEdgeMonoMs) < edgeQuietMs) {
            return false;
        }

        boolean parked = inParkAtRest;
        float spd = auxContextSpeedKmh;
        boolean moving = !parked && spd >= 1.0f;

        long bmsPeriod = (testMode && testAuxBmsIntervalMs > 0L)
                ? testAuxBmsIntervalMs
                : (parked ? 4000L : (moving ? 1250L : 2500L));
        long iebPeriod = (testMode && testAuxIebIntervalMs > 0L)
                ? testAuxIebIntervalMs
                : (parked ? 3500L : (spd < 8.0f ? 1500L : 3000L));
        long imuPeriod = (testMode && testAuxImuIntervalMs > 0L)
                ? testAuxImuIntervalMs
                : 2000L;

        int chosen = 0; // 1 = BMS, 2 = IEB, 3 = IMU
        long bestOverdue = -1L;

        if (state.bmsFailStreak < 3) {
            long overdue = state.lastBmsMonoMs <= 0L
                    ? Long.MAX_VALUE
                    : ((nowMono - state.lastBmsMonoMs) - bmsPeriod);
            if (overdue >= 0L && overdue > bestOverdue) {
                bestOverdue = overdue;
                chosen = 1;
            }
        }
        if (state.iebFailStreak < 3) {
            long overdue = state.lastIebMonoMs <= 0L
                    ? Long.MAX_VALUE
                    : ((nowMono - state.lastIebMonoMs) - iebPeriod);
            if (overdue >= 0L && overdue > bestOverdue) {
                bestOverdue = overdue;
                chosen = 2;
            }
        }
        if ((moving || (testMode && testAuxImuIntervalMs > 0L)) && state.imuFailStreak < 3) {
            long overdue = state.lastImuMonoMs <= 0L
                    ? Long.MAX_VALUE
                    : ((nowMono - state.lastImuMonoMs) - imuPeriod);
            if (overdue >= 0L && overdue > bestOverdue) {
                bestOverdue = overdue;
                chosen = 3;
            }
        }
        if (chosen == 0) {
            return false;
        }

        final String atsh;
        final String atcra;
        final String udsCmd;
        if (chosen == 1) {
            atsh = "ATSH7E4";
            atcra = "ATCRA7EC";
            udsCmd = Elm327BrakeProtocol.CMD_AUX_BMS_220101;
        } else if (chosen == 2) {
            atsh = "ATSH7D1";
            atcra = "ATCRA7D9";
            udsCmd = Elm327BrakeProtocol.CMD_AUX_IEB_220104;
        } else {
            atsh = "ATSH730";
            atcra = "ATCRA738";
            udsCmd = Elm327BrakeProtocol.CMD_AUX_IMU_22F010;
        }

        try {
            String r1 = transport.sendAuxCommand(atsh, 600L);
            String r2 = r1 != null ? transport.sendAuxCommand(atcra, 600L) : null;
            String raw = r2 != null ? transport.sendAuxCommand(udsCmd, 750L) : null;
            long doneMono = monotonicMs();
            if (chosen == 1) {
                state.lastBmsMonoMs = doneMono;
                Elm327BrakeProtocol.AuxBmsReading bms = Elm327BrakeProtocol.decodeBms220101(raw);
                if (bms != null) {
                    state.bmsFailStreak = 0;
                    latestAuxSnapshot = latestAuxSnapshot.withBms(bms, doneMono);
                } else {
                    state.bmsFailStreak++;
                }
            } else if (chosen == 2) {
                state.lastIebMonoMs = doneMono;
                Elm327BrakeProtocol.AuxIebReading ieb = Elm327BrakeProtocol.decodeIeb220104(raw);
                if (ieb != null) {
                    state.iebFailStreak = 0;
                    latestAuxSnapshot = latestAuxSnapshot.withIeb(ieb, doneMono);
                } else {
                    state.iebFailStreak++;
                }
            } else {
                state.lastImuMonoMs = doneMono;
                Elm327BrakeProtocol.AuxImuReading imu = Elm327BrakeProtocol.decodeImu22F010(raw);
                if (imu != null) {
                    state.imuFailStreak = 0;
                    latestAuxSnapshot = latestAuxSnapshot.withImu(imu, doneMono);
                } else {
                    state.imuFailStreak++;
                }
            }
        } finally {
            try {
                transport.sendAuxCommand("ATSH770", 600L);
                transport.sendAuxCommand("ATCRA778", 600L);
            } catch (Throwable ignored) {
            }
            state.pollsSinceLastAux = 0;
            state.lastAuxPollMonoMs = monotonicMs();
        }
        return true;
    }

    private String sendBleCommandInternal(String cmd, long timeoutMs) {
        Elm327BrakeProtocol.GattBinding b = bleBinding;
        String mac = pairedMac;
        Ble s = bleSession;
        if (!bleConnected || b == null || mac.isEmpty() || s == null || !s.isOpen()) {
            return null;
        }
        synchronized (blePromptLock) {
            latestBlePrompt = null;
            blePromptBuf.reset();
        }
        boolean withResponse = !b.writeWithoutResponse;
        List<byte[]> chunks = Elm327BrakeProtocol.encodeCommandChunks(cmd, bleChunkBytes);
        for (int i = 0; i < chunks.size(); i++) {
            s.writeCharacteristic(mac, b.writeUuid, chunks.get(i), withResponse);
        }
        long deadline = System.currentTimeMillis() + Math.max(100L, timeoutMs);
        synchronized (blePromptLock) {
            while (latestBlePrompt == null && bleConnected && enabled && !stopped.get()) {
                long rem = deadline - System.currentTimeMillis();
                if (rem <= 0L) break;
                try {
                    blePromptLock.wait(rem);
                } catch (InterruptedException ie) {
                    Thread.currentThread().interrupt();
                    break;
                }
            }
            return latestBlePrompt;
        }
    }

    // ================= 127.0.0.1 LOOPBACK TCP BRIDGE COEXISTENCE =================

    /**
     * Sub-millisecond when nothing is listening (`ECONNREFUSED`), or verifies live `ATI`
     * answer when `obd-gen5w`'s loopback ELM327 multiplexer is open on `127.0.0.1:<port>`.
     */
    public boolean probeActiveLoopbackBridge(int port) {
        Socket sock = new Socket();
        try {
            InetAddress loopback = InetAddress.getByName("127.0.0.1");
            sock.connect(new InetSocketAddress(loopback, port), 250);
            sock.setTcpNoDelay(true);
            sock.setSoTimeout(700);
            Elm327BrakeProtocol.PromptBuffer promptBuf = new Elm327BrakeProtocol.PromptBuffer();
            String ver = sendSocketElmCommand(sock.getInputStream(), sock.getOutputStream(), promptBuf, "ATI", 700L);
            if (ver != null && !ver.trim().isEmpty()) {
                bridgeRetryAfterMs = 0L;
                return true;
            }
            bridgeRetryAfterMs = System.currentTimeMillis() + 12000L;
            return false;
        } catch (ConnectException ce) {
            return false;
        } catch (IOException ioe) {
            return false;
        } finally {
            try { sock.close(); } catch (Throwable ignored) {}
        }
    }

    /**
     * Connects strictly to `127.0.0.1:<port>` (pure kernel loopback `lo`, zero Wi-Fi/projection impact)
     * and polls `22BC06`. Publicly accessible for deterministic unit tests.
     */
    public boolean tryRunLoopbackBridgeSession(int port) {
        final Socket sock = new Socket();
        try {
            InetAddress loopback = InetAddress.getByName("127.0.0.1");
            sock.connect(new InetSocketAddress(loopback, port), 350);
            sock.setTcpNoDelay(true);
            sock.setSoTimeout(1200);

            final InputStream in = sock.getInputStream();
            final OutputStream out = sock.getOutputStream();
            final Elm327BrakeProtocol.PromptBuffer promptBuf = new Elm327BrakeProtocol.PromptBuffer();

            // Verify live ELM327 response before claiming bridge session
            String ver = sendSocketElmCommand(in, out, promptBuf, "ATI", 1000L);
            if (ver == null || ver.trim().isEmpty()) {
                bridgeRetryAfterMs = System.currentTimeMillis() + 12000L;
                return false;
            }

            // Ensure our direct @hmgapi-ble peripheral session is detached while using obd-gen5w's bridge
            Ble s = bleSession;
            if (bleConnected && s != null && s.isOpen() && !pairedMac.isEmpty()) {
                bleConnected = false;
                s.disconnectDevice(pairedMac);
            }

            activeBridgeSocket = sock;
            bridgeConnected = true;
            bridgeRetryAfterMs = 0L;
            statusSummary = "Loopback Bridge (127.0.0.1:" + port + ")";
            emitDiagnostic("OBD connected via 127.0.0.1:" + port + " bridge");
            notifyListeners();

            for (int i = 0; i < Elm327BrakeProtocol.IGMP_INIT_COMMANDS.length && enabled && !stopped.get(); i++) {
                sendSocketElmCommand(in, out, promptBuf, Elm327BrakeProtocol.IGMP_INIT_COMMANDS[i], 900L);
            }

            int noDataStreak = 0;
            int cmdsInWindow = 0;
            int validReads = 0;
            long windowStartMs = System.currentTimeMillis();
            final AuxPollState auxState = new AuxPollState();
            final AuxTransport bridgeAuxTransport = new AuxTransport() {
                @Override
                public String sendAuxCommand(String cmd, long timeoutMs) {
                    return sendSocketAuxCommand(in, out, promptBuf, sock, cmd, timeoutMs);
                }
            };

            while (enabled && !stopped.get() && !sock.isClosed()) {
                if (maybeRunPendingProbeOnBridge(in, out, promptBuf, sock)) {
                    noDataStreak = 0;
                    continue;
                }
                String raw = sendSocketElmCommand(in, out, promptBuf, Elm327BrakeProtocol.CMD_IGMP_BRAKE_LAMP, 650L);
                if (raw == null) {
                    break;
                }
                cmdsInWindow++;
                long nowWall = System.currentTimeMillis();
                if (nowWall - windowStartMs >= 1500L) {
                    pollHz = (cmdsInWindow * 1000.0f) / (float) (nowWall - windowStartMs);
                    cmdsInWindow = 0;
                    windowStartMs = nowWall;
                }

                Elm327BrakeProtocol.IgmpBrakeReading reading = Elm327BrakeProtocol.decodeIgmpBrakeResponse(raw);
                if (reading != null) {
                    noDataStreak = 0;
                    validReads++;
                    long sampleMono = monotonicMs();
                    auxState.onPrimaryBrakeLampRead(reading.brakeLampLit, sampleMono);
                    latestSample = new BrakeEvaluator.ObdSample(
                            true,
                            "BRIDGE",
                            sampleMono,
                            reading.rawCode,
                            reading.brakeLampLit,
                            reading.pedalBit);
                    statusSummary = "Bridge 127.0.0.1:" + port;
                    boolean polledAux = maybePollOneAuxEcu(auxState, bridgeAuxTransport, sampleMono);
                    notifyListeners();
                    if (testMode && validReads >= testBridgeMaxReads) {
                        return true;
                    }
                    if (!polledAux) {
                        sleepUnlessProbeQueued(testMode ? 2L : 20L);
                    }
                } else {
                    noDataStreak++;
                    if (noDataStreak >= 3) {
                        pollHz = 0.2f;
                        latestSample = BrakeEvaluator.ObdSample.disconnected();
                        latestAuxSnapshot = Elm327BrakeProtocol.ObdAuxSnapshot.empty();
                        statusSummary = "Bridge Standby (IG OFF / No BLE)";
                        notifyListeners();
                        if (testMode) {
                            return false;
                        }
                        sleepUnlessProbeQueued(4000L);
                    } else {
                        sleepUnlessProbeQueued(150L);
                    }
                }
            }
            return true;
        } catch (ConnectException ce) {
            return false;
        } catch (IOException ioe) {
            return false;
        } finally {
            bridgeConnected = false;
            activeBridgeSocket = null;
            pollHz = 0.0f;
            if (!testMode && !bleConnected) {
                latestSample = BrakeEvaluator.ObdSample.disconnected();
                latestAuxSnapshot = Elm327BrakeProtocol.ObdAuxSnapshot.empty();
            }
            try { sock.close(); } catch (Throwable ignored) {}
            wakeProbeWaiters();
            notifyListeners();
        }
    }

    private boolean maybeRunPendingProbeOnBridge(
            final InputStream in,
            final OutputStream out,
            final Elm327BrakeProtocol.PromptBuffer promptBuf,
            final Socket sock) {
        final ProbeJob job;
        synchronized (probeLock) {
            if (activeProbeJob == null || activeProbeJob.started || activeProbeJob.done) {
                return false;
            }
            job = activeProbeJob;
            job.started = true;
        }
        probeRunning = true;
        statusSummary = "OBD UDS Probe (bridge read-only 0x22)...";
        notifyListeners();
        try {
            job.task.run(new ObdUdsDiffProbe.Transport() {
                @Override
                public String sendProbeCommand(String cmd, long timeoutMs) {
                    return sendSocketProbeCommand(in, out, promptBuf, sock, cmd, timeoutMs);
                }
            });
        } catch (Throwable ignored) {
        } finally {
            try {
                if (!sock.isClosed() && enabled && !stopped.get()) {
                    sock.setSoTimeout(1200);
                    sendSocketElmCommand(in, out, promptBuf, "ATST19", 700L);
                    sendSocketElmCommand(in, out, promptBuf, "ATSH770", 700L);
                    sendSocketElmCommand(in, out, promptBuf, "ATCRA778", 700L);
                }
            } catch (Throwable ignored) {
            }
            probeRunning = false;
            synchronized (probeLock) {
                job.done = true;
                if (activeProbeJob == job) {
                    activeProbeJob = null;
                }
                probeLock.notifyAll();
            }
            notifyListeners();
        }
        return true;
    }

    private static String sendSocketProbeCommand(
            InputStream in,
            OutputStream out,
            Elm327BrakeProtocol.PromptBuffer promptBuf,
            Socket sock,
            String cmd,
            long timeoutMs) {
        if (!Elm327BrakeProtocol.isSafeProbeCommand(cmd)) {
            return null;
        }
        try {
            int soMs = (int) Math.max(400L, Math.min(2500L, timeoutMs));
            sock.setSoTimeout(soMs);
            return sendSocketCommandInternal(in, out, promptBuf, cmd, timeoutMs);
        } catch (SocketTimeoutException ste) {
            return null;
        } catch (IOException ioe) {
            return null;
        }
    }

    private static String sendSocketAuxCommand(
            InputStream in,
            OutputStream out,
            Elm327BrakeProtocol.PromptBuffer promptBuf,
            Socket sock,
            String cmd,
            long timeoutMs) {
        if (!Elm327BrakeProtocol.isSafeAuxTelemetryCommand(cmd) || sock.isClosed()) {
            return null;
        }
        try {
            int soMs = (int) Math.max(400L, Math.min(1200L, timeoutMs));
            sock.setSoTimeout(soMs);
            return sendSocketCommandInternal(in, out, promptBuf, cmd, timeoutMs);
        } catch (SocketTimeoutException ste) {
            return null;
        } catch (IOException ioe) {
            return null;
        } finally {
            try {
                if (!sock.isClosed()) {
                    sock.setSoTimeout(1200);
                }
            } catch (Throwable ignored) {
            }
        }
    }

    private static String sendSocketElmCommand(
            InputStream in,
            OutputStream out,
            Elm327BrakeProtocol.PromptBuffer promptBuf,
            String cmd,
            long timeoutMs) throws IOException {
        if (!Elm327BrakeProtocol.isSafeCommand(cmd)) {
            return null;
        }
        return sendSocketCommandInternal(in, out, promptBuf, cmd, timeoutMs);
    }

    private static String sendSocketCommandInternal(
            InputStream in,
            OutputStream out,
            Elm327BrakeProtocol.PromptBuffer promptBuf,
            String cmd,
            long timeoutMs) throws IOException {
        promptBuf.reset();
        out.write((cmd.trim() + "\r").getBytes(Elm327BrakeProtocol.ASCII));
        out.flush();

        byte[] buf = new byte[256];
        long deadline = System.currentTimeMillis() + Math.max(150L, timeoutMs);
        while (System.currentTimeMillis() < deadline) {
            int n = in.read(buf);
            if (n < 0) {
                return null;
            }
            List<String> done = promptBuf.feed(buf, 0, n);
            if (!done.isEmpty()) {
                return done.get(done.size() - 1);
            }
        }
        return null;
    }

    private void closeBridgeSocketQuiet() {
        Socket s = activeBridgeSocket;
        activeBridgeSocket = null;
        bridgeConnected = false;
        if (s != null) {
            try { s.close(); } catch (Throwable ignored) {}
        }
    }

    // ================= HMG-API @HMGAPI-BLE LISTENER =================

    private final class HmgBleListener extends Ble.SimpleListener {

        @Override
        public void onSessionReady() {
            bleBridgeReady = true;
            notifyListeners();
        }

        @Override
        public void onScanStateChanged(boolean scanning) {
            bleScanning = scanning;
            if (!scanning) {
                wakeCoordinator();
            }
            notifyListeners();
        }

        @Override
        public void onAdvertisement(Ble.AdvRecord record) {
            if (record == null || record.mac == null) return;
            String upper = safeUpper(record.mac);
            String rawNewName = record.localName == null ? "" : record.localName.trim();
            boolean hasRealNewName = !rawNewName.isEmpty() && !"BLE Device".equalsIgnoreCase(rawNewName);

            if (upper.equals(pairedMac)) {
                boolean changedMeta = false;
                if (record.addrType == 0 || record.addrType == 1) {
                    if (pairedAddrType != record.addrType) {
                        pairedAddrType = record.addrType;
                        changedMeta = true;
                    }
                }
                if (hasRealNewName
                        && !Elm327BrakeProtocol.isLikelyBvm02Device(rawNewName)
                        && (pairedName.isEmpty()
                                || "BLE OBD-II".equalsIgnoreCase(pairedName)
                                || "BLE Device".equalsIgnoreCase(pairedName))) {
                    pairedName = rawNewName;
                    changedMeta = true;
                }
                if (changedMeta && store != null) {
                    store.save(pairedMac, pairedName, pairedAddrType);
                }
                loggedWakeMissInOutage = false;
                nextBleReconnectMs = 0L;
                synchronized (pairedAdvLock) {
                    lastPairedAdvMs = System.currentTimeMillis();
                    pairedAdvLock.notifyAll();
                }
            }

            synchronized (discovered) {
                DiscoveredDevice prev = discovered.get(upper);
                boolean hasRealPrevName = prev != null
                        && prev.name != null
                        && !prev.name.trim().isEmpty()
                        && !"BLE Device".equalsIgnoreCase(prev.name.trim());
                String mergedName = hasRealNewName
                        ? rawNewName
                        : (hasRealPrevName ? prev.name : "BLE Device");

                List<String> mergedUuids = new ArrayList<String>();
                if (prev != null && prev.serviceUuids != null) {
                    for (int i = 0; i < prev.serviceUuids.size(); i++) {
                        String u = prev.serviceUuids.get(i);
                        if (u != null && !mergedUuids.contains(u)) {
                            mergedUuids.add(u);
                        }
                    }
                }
                if (record.serviceUuids != null) {
                    for (int i = 0; i < record.serviceUuids.size(); i++) {
                        String u = record.serviceUuids.get(i);
                        if (u != null && !u.trim().isEmpty()) {
                            String norm = Elm327BrakeProtocol.normUuid(u);
                            if (!mergedUuids.contains(norm)) {
                                mergedUuids.add(norm);
                            }
                        }
                    }
                }

                boolean isBvm = (prev != null && prev.likelyBvm02)
                        || knownBvm02Macs.contains(upper)
                        || Elm327BrakeProtocol.isLikelyBvm02Device(mergedName);
                if (isBvm) {
                    knownBvm02Macs.add(upper);
                }
                boolean isObd = !isBvm && Elm327BrakeProtocol.isLikelyObdAdapter(mergedName, mergedUuids);
                int mergedAddrType = (record.addrType == 0 || record.addrType == 1)
                        ? record.addrType
                        : (prev != null ? prev.addrType : record.addrType);

                discovered.put(upper, new DiscoveredDevice(
                        upper, mergedAddrType, record.rssi, mergedName, isObd, isBvm, mergedUuids));
            }

            if (upper.equals(pairedMac)) {
                if (!testMode && manualScanActive && enabled && !bleConnected && !bleConnecting && !bleGattRejected) {
                    manualScanActive = false;
                    scanGeneration++;
                    bleScanning = false;
                    Ble s = bleSession;
                    if (s != null && s.isOpen()) {
                        s.stopScan();
                    }
                    statusSummary = "BLE scan found " + shortName(pairedName, pairedMac) + "; connecting...";
                    emitDiagnostic(statusSummary);
                }
                wakeCoordinator();
            }
            notifyListeners();
        }

        @Override
        public void onConnectionStateChanged(String mac, boolean connected, int handleOrReason) {
            if (mac == null || !mac.equalsIgnoreCase(pairedMac)) return;
            String upper = safeUpper(mac);
            if (connected) {
                bleConnecting = true;
                bleConnectStartedMs = System.currentTimeMillis();
                synchronized (discoveredServicesByMac) {
                    discoveredServicesByMac.remove(upper);
                }
                synchronized (discoveredCharsByMac) {
                    discoveredCharsByMac.remove(upper);
                }
                notifyListeners();
                return;
            }

            boolean wasConnected = bleConnected;
            bleConnecting = false;
            bleConnected = false;
            bleBinding = null;
            synchronized (blePromptLock) {
                blePromptLock.notifyAll();
            }
            synchronized (notifyReadyLock) {
                notifyReadyLock.notifyAll();
            }
            if (suppressNextDisconnectBackoff) {
                suppressNextDisconnectBackoff = false;
                wakeCoordinator();
                notifyListeners();
                return;
            }
            if (pendingTargetedSvcRetry) {
                pendingTargetedSvcRetry = false;
                Ble s = bleSession;
                if (s != null && s.isOpen() && enabled) {
                    bleConnecting = true;
                    bleConnectStartedMs = System.currentTimeMillis();
                    s.connectDevice(pairedMac, effectiveConnectAddrType(), bleServiceFilter);
                }
                return;
            }
            bleTimeoutStreak++;
            long backoff = Math.min(15000L, 2500L * bleTimeoutStreak);
            nextBleReconnectMs = System.currentTimeMillis() + backoff;
            String discMsg = String.format(Locale.US, "BLE disconnected (0x%02x)",
                    Integer.valueOf(handleOrReason & 0xFF));
            if (!bridgeConnected && !bleGattRejected && !statusSummary.startsWith("BLE GATT incomplete")) {
                statusSummary = discMsg;
            }
            if (wasConnected) {
                emitDiagnostic("OBD " + discMsg);
            }
            wakeCoordinator();
            notifyListeners();
        }

        @Override
        public void onServiceDiscovered(String mac, String serviceUuid, int startHandle, int endHandle) {
            String effective = (mac != null && !mac.isEmpty()) ? safeUpper(mac) : pairedMac;
            if (effective.isEmpty() || serviceUuid == null) return;
            String norm = Elm327BrakeProtocol.normUuid(serviceUuid);
            synchronized (discoveredServicesByMac) {
                List<String> list = discoveredServicesByMac.get(effective);
                if (list == null) {
                    list = new ArrayList<String>();
                    discoveredServicesByMac.put(effective, list);
                }
                if (!list.contains(norm)) {
                    list.add(norm);
                }
            }
        }

        @Override
        public void onCharacteristicDiscovered(
                String mac,
                String serviceUuid,
                String charUuid,
                int valueHandle,
                int properties,
                int cccdHandle) {
            String effective = (mac != null && !mac.isEmpty()) ? safeUpper(mac) : pairedMac;
            if (effective.isEmpty() || charUuid == null) return;
            String norm = Elm327BrakeProtocol.normUuid(charUuid);
            synchronized (discoveredCharsByMac) {
                Map<String, Integer> map = discoveredCharsByMac.get(effective);
                if (map == null) {
                    map = new LinkedHashMap<String, Integer>();
                    discoveredCharsByMac.put(effective, map);
                }
                map.put(norm, Integer.valueOf(properties));
            }
        }

        @Override
        public void onGattReady(String mac, int mtu) {
            String effective = (mac != null && !mac.isEmpty()) ? safeUpper(mac) : pairedMac;
            if (effective.isEmpty() || !effective.equalsIgnoreCase(pairedMac)) return;
            bleConnecting = false;

            Map<String, Integer> charProps;
            synchronized (discoveredCharsByMac) {
                Map<String, Integer> raw = discoveredCharsByMac.get(pairedMac);
                charProps = raw == null
                        ? Collections.<String, Integer>emptyMap()
                        : new LinkedHashMap<String, Integer>(raw);
            }

            Ble s = bleSession;
            // Defense-in-depth LNEX BVM02 read-only fff1 protection before resolving bindings
            boolean bvmGatt = Elm327BrakeProtocol.isBvm02GattSignature(charProps);
            if (bvmGatt) {
                knownBvm02Macs.add(effective);
                synchronized (discovered) {
                    DiscoveredDevice prev = discovered.get(effective);
                    if (prev != null && !prev.likelyBvm02) {
                        discovered.put(effective, new DiscoveredDevice(
                                prev.mac, prev.addrType, prev.rssi, prev.name, false, true, prev.serviceUuids));
                    }
                }
                if (s != null && s.isOpen()) {
                    s.protectCharacteristic(pairedMac, "fff1");
                }
                bleGattRejected = true;
                bleConnected = false;
                statusSummary = "Incompatible GATT (safety rejected)";
                emitDiagnostic("OBD BLE rejected BVM02 GATT (" + pairedMac + ")");
                if (s != null && s.isOpen()) {
                    suppressNextDisconnectBackoff = true;
                    s.disconnectDevice(pairedMac);
                }
                notifyListeners();
                return;
            }

            List<Elm327BrakeProtocol.GattBinding> cands = Elm327BrakeProtocol.resolveAdapterBindings(charProps);
            if (cands.isEmpty()) {
                List<String> svcs;
                synchronized (discoveredServicesByMac) {
                    List<String> raw = discoveredServicesByMac.get(pairedMac);
                    svcs = raw == null ? Collections.<String>emptyList() : new ArrayList<String>(raw);
                }
                String nextSvc = pickNextServiceOverride(svcs, charProps);
                if (nextSvc != null && s != null && s.isOpen()) {
                    bleServiceFilter = nextSvc;
                    pendingTargetedSvcRetry = true;
                    s.disconnectDevice(pairedMac);
                    return;
                }
                if (charProps.isEmpty() || Elm327BrakeProtocol.isKnownObdAdapterName(pairedName)) {
                    // Transient incomplete/aborted GATT discovery: retry automatically rather than permanently latching bleGattRejected
                    bleServiceFilter = null;
                    bleConnected = false;
                    bleTimeoutStreak++;
                    nextBleReconnectMs = System.currentTimeMillis() + Math.min(10000L, 2000L * bleTimeoutStreak);
                    statusSummary = "BLE GATT incomplete; retrying...";
                    emitDiagnostic("OBD BLE GATT incomplete; retrying (" + shortName(pairedName, pairedMac) + ")");
                    if (s != null && s.isOpen()) {
                        suppressNextDisconnectBackoff = true;
                        s.disconnectDevice(pairedMac);
                    }
                    wakeCoordinator();
                    notifyListeners();
                    return;
                }
                bleGattRejected = true;
                bleConnected = false;
                statusSummary = "Incompatible GATT (no OBD UART)";
                emitDiagnostic("OBD BLE incompatible GATT (" + shortName(pairedName, pairedMac) + ")");
                if (s != null && s.isOpen()) {
                    suppressNextDisconnectBackoff = true;
                    s.disconnectDevice(pairedMac);
                }
                notifyListeners();
                return;
            }

            closeBridgeSocketQuiet();
            Elm327BrakeProtocol.GattBinding primary = cands.get(0);
            bleCandidates = cands;
            bleBinding = primary;
            bleChunkBytes = Math.min(180, Math.max(20, mtu - 3));
            bleConnected = true;
            bleTimeoutStreak = 0;
            lastWakeScanStreak = 0;
            lastRecycledStreak = 0;
            loggedWakeMissInOutage = false;
            statusSummary = "BLE GATT Ready (" + primary.profileName + ")";
            emitDiagnostic("OBD BLE connected (" + shortName(pairedName, pairedMac) + ", " + primary.profileName + ")");
            synchronized (notifyReadyLock) {
                lastNotifyReadyUuid = "";
            }
            enableCharacteristicStream(s, pairedMac, primary.notifyUuid, charProps);
            wakeCoordinator();
            notifyListeners();
        }

        @Override
        public void onMtuChanged(String mac, int mtu) {
            if ((mac == null || mac.equalsIgnoreCase(pairedMac)) && mtu >= 23) {
                bleChunkBytes = Math.min(180, Math.max(20, mtu - 3));
            }
        }

        @Override
        public void onNotifyStateChanged(String mac, String charUuid, boolean enabledFlag) {
            if ((mac == null || mac.equalsIgnoreCase(pairedMac)) && charUuid != null && enabledFlag) {
                synchronized (notifyReadyLock) {
                    lastNotifyReadyUuid = Elm327BrakeProtocol.normUuid(charUuid);
                    notifyReadyLock.notifyAll();
                }
            }
        }

        @Override
        public void onCharacteristicChanged(String mac, String charUuid, byte[] value) {
            Elm327BrakeProtocol.GattBinding b = bleBinding;
            if (value == null || b == null) return;
            if (mac != null && !mac.isEmpty() && !mac.equalsIgnoreCase(pairedMac)) return;
            if (!Elm327BrakeProtocol.normUuid(b.notifyUuid).equals(Elm327BrakeProtocol.normUuid(charUuid))) {
                return;
            }
            List<String> done = blePromptBuf.feed(value);
            if (!done.isEmpty()) {
                synchronized (blePromptLock) {
                    latestBlePrompt = done.get(done.size() - 1);
                    blePromptLock.notifyAll();
                }
            }
        }

        @Override
        public void onError(String mac, String error) {
            if (mac != null && !mac.isEmpty() && !mac.equalsIgnoreCase(pairedMac)) {
                return;
            }
            String err = error == null ? "UNKNOWN" : error.trim();
            if (err.startsWith("CONNECT_")
                    || err.startsWith("MAX_CONNECTIONS")
                    || err.startsWith("SHARED_ACL")
                    || err.startsWith("GATT_DISCOVERY")
                    || err.startsWith("NOT_CONNECTED")) {
                bleConnecting = false;
                bleConnected = false;
                bleBinding = null;
                bleTimeoutStreak++;
                long backoff = Math.min(15000L, 2500L * bleTimeoutStreak);
                nextBleReconnectMs = System.currentTimeMillis() + backoff;
                if (!bridgeConnected && !bleGattRejected) {
                    statusSummary = err.startsWith("CONNECT_ALREADY_EXISTS")
                            ? "BLE link busy; resetting (" + err + ")"
                            : "BLE retry pending (" + err + ")";
                }
                if (bleTimeoutStreak == 1 || bleTimeoutStreak == 3 || err.startsWith("CONNECT_ALREADY_EXISTS")) {
                    emitDiagnostic("OBD BLE error: " + err + " (streak=" + bleTimeoutStreak + ")");
                }
                if (err.startsWith("CONNECT_ALREADY_EXISTS")) {
                    Ble s = bleSession;
                    if (s != null && s.isOpen() && !pairedMac.isEmpty()) {
                        suppressNextDisconnectBackoff = true;
                        s.disconnectDevice(pairedMac);
                    }
                }
                synchronized (blePromptLock) {
                    blePromptLock.notifyAll();
                }
                synchronized (notifyReadyLock) {
                    notifyReadyLock.notifyAll();
                }
                wakeCoordinator();
                notifyListeners();
            }
        }

        @Override
        public void onSessionClosed(String reason) {
            bleSession = null;
            bleBridgeReady = false;
            bleScanning = false;
            bleConnected = false;
            bleConnecting = false;
            bleBinding = null;
            if (!bridgeConnected && enabled && !stopped.get()) {
                statusSummary = "BLE session closed (" + reason + ")";
            }
            synchronized (blePromptLock) {
                blePromptLock.notifyAll();
            }
            synchronized (notifyReadyLock) {
                notifyReadyLock.notifyAll();
            }
            wakeCoordinator();
            notifyListeners();
        }
    }

    private String pickNextServiceOverride(List<String> svcs, Map<String, Integer> charProps) {
        if (svcs == null || svcs.isEmpty()) return null;
        if (charProps != null) {
            Integer p4 = charProps.get("fff4");
            Integer p1 = charProps.get("fff1");
            if (p4 != null && (p4.intValue() & (Elm327BrakeProtocol.PROP_NOTIFY | Elm327BrakeProtocol.PROP_INDICATE)) != 0) {
                boolean f1Active = p1 != null && (p1.intValue() & 0x3C) != 0;
                if (!f1Active) return null; // Never retry BVM02!
            }
        }
        synchronized (triedServiceOverrides) {
            for (int i = 0; i < svcs.size(); i++) {
                String s = Elm327BrakeProtocol.normUuid(svcs.get(i));
                if (s.isEmpty() || "1800".equals(s) || "1801".equals(s) || "180a".equals(s) || "180f".equals(s)) {
                    continue;
                }
                if (!triedServiceOverrides.contains(s)) {
                    triedServiceOverrides.add(s);
                    return s;
                }
            }
        }
        return null;
    }

    private static String safeUpper(String s) {
        return s == null ? "" : s.trim().toUpperCase(Locale.US);
    }

    private static String shortName(String name, String mac) {
        if (name != null && !name.trim().isEmpty()) {
            return name.trim();
        }
        return mac;
    }

    private static void sleepQuiet(long ms) {
        try {
            Thread.sleep(ms);
        } catch (InterruptedException ie) {
            Thread.currentThread().interrupt();
        }
    }
}
