package dev.lemoyne.brakeindicator;

import java.nio.charset.Charset;
import java.util.ArrayList;
import java.util.Collections;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;

/**
 * Pure Java ELM327 / STN BLE & TCP framing, GATT characteristic resolver,
 * LNEX BVM02 hardware safety exclusion, ISO 15765-4 (ISO-TP) reassembler,
 * and Hyundai/Kia E-GMP IGMP (`770` -> `778`, UDS `22 BC06`) brake-lamp decoder.
 */
public final class Elm327BrakeProtocol {

    public static final Charset ASCII = Charset.forName("US-ASCII");

    // BLE UART profiles used across Veepeak OBDCheck BLE, Vgate, OBDLink, ISSC, and Nordic NUS
    public static final String UUID_ISSC_SERVICE  = "49535343-fe7d-4ae5-8fa9-9fafd205e455";
    public static final String UUID_ISSC_NOTIFY   = "49535343-1e4d-4bd9-ba61-23c647249616";
    public static final String UUID_ISSC_WRITE    = "49535343-8841-43f4-a8d4-ecbe34729bb3";
    public static final String UUID_ISSC_AIRPATCH = "49535343-aca3-481c-91ec-d85e28a60318";

    public static final String UUID_NUS_SERVICE   = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
    public static final String UUID_NUS_WRITE     = "6e400002-b5a3-f393-e0a9-e50e24dcca9e";
    public static final String UUID_NUS_NOTIFY    = "6e400003-b5a3-f393-e0a9-e50e24dcca9e";

    public static final String UUID_VLINK_SERVICE = "e7810a71-73ae-499d-8c15-faa9aef0c3f2";
    public static final String UUID_VLINK_RW_NOT  = "bef8d6c9-9c21-4c9e-b632-bd58c1009f9f";

    // BluetoothGattCharacteristic property bitmasks (API 19)
    public static final int PROP_READ          = 0x02;
    public static final int PROP_WRITE_NO_RESP = 0x04;
    public static final int PROP_WRITE         = 0x08;
    public static final int PROP_NOTIFY        = 0x10;
    public static final int PROP_INDICATE      = 0x20;

    /**
     * E-GMP IGMP (`770` -> `778`) fast brake-lamp UDS polling setup:
     * 11-bit 500 kbps ISO 15765-4 CAN, headers ON (`ATH1`), spaces OFF (`ATS0`),
     * `ATST19` (~100 ms timeout), targeting IGMP `770` with receive filter `778`.
     */
    public static final String[] IGMP_INIT_COMMANDS = {
        "ATE0",
        "ATL0",
        "ATS0",
        "ATH1",
        "ATSP6",
        "ATCAF1",
        "ATCFC1",
        "ATAT1",
        "ATST19",
        "ATSH770",
        "ATCRA778"
    };

    public static final String CMD_IGMP_BRAKE_LAMP = "22BC06";
    public static final int IGMP_RX_CAN_ID = 0x778;

    // Interleaved read-only E-GMP aux-OBD ground-truth telemetry (BMS, IEB, ADAS/IMU)
    public static final String CMD_AUX_BMS_220101 = "220101";
    public static final String CMD_AUX_IEB_220104 = "220104";
    public static final String CMD_AUX_IMU_22F010 = "22F010";
    public static final int AUX_BMS_RX_CAN_ID = 0x7EC;
    public static final int AUX_IEB_RX_CAN_ID = 0x7D9;
    public static final int AUX_IMU_RX_CAN_ID = 0x738;

    private static final String[] KNOWN_OBD_NAME_TOKENS = {
        "obdcheck",
        "veepeak",
        "obdii",
        "obd-ii",
        "obd2",
        "obdble",
        "ios-vlink",
        "v-link",
        "vgate",
        "icar",
        "elm327",
        "carista",
        "konnwei",
        "nexas",
        "viecar",
        "obdlink"
    };

    private static final String[] KNOWN_BVM02_NAME_TOKENS = {
        "bvm02",
        "bl-",
        "carcell",
        "batterysense",
        "batmonitor"
    };

    private Elm327BrakeProtocol() {}

    public static final class GattBinding {
        public final String profileName;
        public final String notifyUuid;
        public final String writeUuid;
        public final boolean writeWithoutResponse;
        public final int writeProps;

        public GattBinding(String profileName, String notifyUuid, String writeUuid,
                           boolean writeWithoutResponse, int writeProps) {
            this.profileName = profileName;
            this.notifyUuid = notifyUuid;
            this.writeUuid = writeUuid;
            this.writeWithoutResponse = writeWithoutResponse;
            this.writeProps = writeProps;
        }

        public boolean supportsAlternateWriteMode() {
            return (writeProps & (PROP_WRITE | PROP_WRITE_NO_RESP)) == (PROP_WRITE | PROP_WRITE_NO_RESP);
        }

        public GattBinding withWriteWithoutResponse(boolean wnr) {
            return new GattBinding(profileName, notifyUuid, writeUuid, wnr, writeProps);
        }
    }

    public static final class IsoTpMessage {
        public final int canId;
        public final byte[] payload;

        public IsoTpMessage(int canId, byte[] payload) {
            this.canId = canId;
            this.payload = payload;
        }
    }

    /**
     * Decoded Hyundai/Kia E-GMP IGMP (`770` -> `778`, `22 BC06`) brake-lamp status.
     *
     * Verified across 2022-2025 Kia EV6 and Hyundai Ioniq 5/6 signalsets & real-vehicle frames:
     * - `payload` = `[0x62, 0xBC, 0x06, A, B, C, D, E, ...]` (8 to 11+ bytes)
     * - `rawCode = payload[7] & 0xFF` (data byte E, bitOffset 32):
     *     - `0` (`0x00`)                                 -> Brake lights OFF
     *     - `4` (`0x04`), `36` (`0x24`),
     *       `40` (`0x28`), `44` (`0x2C`, bit `0` = `0`)  -> Brake lights ON via Regen / i-Pedal / SCC / Auto-Hold (no pedal)
     *     - `37` (`0x25`), `41` (`0x29`),
     *       `45` (`0x2D`, bit `0` = `1`)                 -> Brake lights ON with physical brake pedal switch active
     */
    public static final class IgmpBrakeReading {
        public final int rawCode;
        public final boolean brakeLampLit;
        public final boolean pedalBit;
        public final String rawPayloadHex;

        public IgmpBrakeReading(int rawCode, boolean brakeLampLit, boolean pedalBit, String rawPayloadHex) {
            this.rawCode = rawCode;
            this.brakeLampLit = brakeLampLit;
            this.pedalBit = pedalBit;
            this.rawPayloadHex = rawPayloadHex == null ? "" : rawPayloadHex;
        }
    }

    /**
     * Decoded Hyundai/Kia E-GMP BMS ({@code 7E4 -> 7EC}, UDS {@code 22 0101}) HV traction telemetry.
     * Verified against 2022-2025 Ioniq 5/6 & EV6 real-vehicle captures (62-byte payload):
     * - {@code hvCurrentA}: {@code s16be(payload[13..14]) / 10.0f} ({@code +} discharge, {@code -} HV regen)
     * - {@code hvVoltageV}: {@code u16be(payload[15..16]) / 10.0f}
     * - {@code hvPowerKw}: {@code (hvCurrentA * hvVoltageV) / 1000.0f}
     * - {@code motor1Rpm}: {@code s16be(payload[56..57])}, {@code motor2Rpm}: {@code s16be(payload[58..59])}
     */
    public static final class AuxBmsReading {
        public final float hvCurrentA;
        public final float hvVoltageV;
        public final float hvPowerKw;
        public final int motor1Rpm;
        public final int motor2Rpm;

        public AuxBmsReading(float hvCurrentA, float hvVoltageV, float hvPowerKw, int motor1Rpm, int motor2Rpm) {
            this.hvCurrentA = hvCurrentA;
            this.hvVoltageV = hvVoltageV;
            this.hvPowerKw = hvPowerKw;
            this.motor1Rpm = motor1Rpm;
            this.motor2Rpm = motor2Rpm;
        }
    }

    /**
     * Decoded Hyundai/Kia E-GMP IEB ({@code 7D1 -> 7D9}, UDS {@code 22 0104}) hydraulic & Auto-Hold state.
     * Verified against live Ioniq 5 UDS captures (46-byte payload):
     * - {@code caliperPressureRaw}: {@code u16be(payload[19..20])} (clamped caliper pressure, stays non-zero during Auto-Hold)
     * - {@code autoHoldArmed}: {@code (payload[25] & 0x02) != 0} ({@code 0xF0} vs {@code 0xF2})
     * - {@code pedalSwitchFlag}: {@code (payload[26] & 0x04) != 0} ({@code 0xF4} pressed vs {@code 0xF0} lifted)
     * - {@code standstillHoldFlag}: {@code (payload[27] & 0x01) != 0} ({@code 0xFC} vs {@code 0xFD} raw IEB standstill-hold flag)
     * - {@code pedalPressureRaw}: {@code u16be(payload[41..42])} ({@code 0} when foot lifted under Auto-Hold)
     */
    public static final class AuxIebReading {
        public final boolean autoHoldArmed;
        public final boolean standstillHoldFlag;
        public final boolean pedalSwitchFlag;
        public final int caliperPressureRaw;
        public final int pedalPressureRaw;

        public AuxIebReading(
                boolean autoHoldArmed,
                boolean standstillHoldFlag,
                boolean pedalSwitchFlag,
                int caliperPressureRaw,
                int pedalPressureRaw) {
            this.autoHoldArmed = autoHoldArmed;
            this.standstillHoldFlag = standstillHoldFlag;
            this.pedalSwitchFlag = pedalSwitchFlag;
            this.caliperPressureRaw = caliperPressureRaw;
            this.pedalPressureRaw = pedalPressureRaw;
        }
    }

    /**
     * Decoded Hyundai/Kia E-GMP ADAS/IMU ({@code 730 -> 738}, UDS {@code 22 F010}) 3-axis raw inertial channels.
     * Verified against live Ioniq 5 UDS captures (34-byte payload):
     * - {@code axRaw}: {@code u16le(payload[17..18]) - 32768}
     * - {@code ayRaw}: {@code u16le(payload[19..20]) - 32768}
     * - {@code azRaw}: {@code u16le(payload[21..22]) - 32768}
     */
    public static final class AuxImuReading {
        public final int axRaw;
        public final int ayRaw;
        public final int azRaw;

        public AuxImuReading(int axRaw, int ayRaw, int azRaw) {
            this.axRaw = axRaw;
            this.ayRaw = ayRaw;
            this.azRaw = azRaw;
        }
    }

    /**
     * Immutable container holding the latest interleaved aux-OBD ground-truth readings and their
     * monotonic timestamps. Recorded to CSV telemetry only; never consumed by {@link BrakeModel}.
     */
    public static final class ObdAuxSnapshot {
        private static final ObdAuxSnapshot EMPTY = new ObdAuxSnapshot(null, -1L, null, -1L, null, -1L);

        public final AuxBmsReading bms;
        public final long bmsMonoMs;
        public final AuxIebReading ieb;
        public final long iebMonoMs;
        public final AuxImuReading imu;
        public final long imuMonoMs;

        public ObdAuxSnapshot(
                AuxBmsReading bms,
                long bmsMonoMs,
                AuxIebReading ieb,
                long iebMonoMs,
                AuxImuReading imu,
                long imuMonoMs) {
            this.bms = bms;
            this.bmsMonoMs = bmsMonoMs;
            this.ieb = ieb;
            this.iebMonoMs = iebMonoMs;
            this.imu = imu;
            this.imuMonoMs = imuMonoMs;
        }

        public static ObdAuxSnapshot empty() {
            return EMPTY;
        }

        public ObdAuxSnapshot withBms(AuxBmsReading nextBms, long monoMs) {
            return new ObdAuxSnapshot(nextBms, monoMs, ieb, iebMonoMs, imu, imuMonoMs);
        }

        public ObdAuxSnapshot withIeb(AuxIebReading nextIeb, long monoMs) {
            return new ObdAuxSnapshot(bms, bmsMonoMs, nextIeb, monoMs, imu, imuMonoMs);
        }

        public ObdAuxSnapshot withImu(AuxImuReading nextImu, long monoMs) {
            return new ObdAuxSnapshot(bms, bmsMonoMs, ieb, iebMonoMs, nextImu, monoMs);
        }

        public long bmsAgeMsAt(long nowMonoMs) {
            return (bms == null || bmsMonoMs <= 0L) ? -1L : Math.max(0L, nowMonoMs - bmsMonoMs);
        }

        public long iebAgeMsAt(long nowMonoMs) {
            return (ieb == null || iebMonoMs <= 0L) ? -1L : Math.max(0L, nowMonoMs - iebMonoMs);
        }

        public long imuAgeMsAt(long nowMonoMs) {
            return (imu == null || imuMonoMs <= 0L) ? -1L : Math.max(0L, nowMonoMs - imuMonoMs);
        }
    }

    public static final class PromptBuffer {
        private static final int MAX_BUFFER_CHARS = 8192;
        private final StringBuilder sb = new StringBuilder(256);

        public synchronized List<String> feed(byte[] chunk) {
            return feed(chunk, 0, chunk == null ? 0 : chunk.length);
        }

        public synchronized List<String> feed(byte[] chunk, int off, int len) {
            List<String> completed = new ArrayList<String>();
            if (chunk == null || len <= 0) {
                return completed;
            }
            int end = Math.min(chunk.length, off + len);
            for (int i = Math.max(0, off); i < end; i++) {
                int b = chunk[i] & 0xFF;
                if (b == 0) {
                    continue;
                }
                char c = (char) b;
                if (c == '>') {
                    completed.add(sb.toString().trim());
                    sb.setLength(0);
                } else {
                    if (sb.length() >= MAX_BUFFER_CHARS) {
                        sb.delete(0, sb.length() - 1024);
                    }
                    sb.append(c);
                }
            }
            return completed;
        }

        public synchronized void reset() {
            sb.setLength(0);
        }
    }

    public static String normUuid(String raw) {
        if (raw == null) return "";
        String s = raw.trim().toLowerCase(Locale.US);
        if (s.startsWith("0x")) s = s.substring(2);
        if (s.length() == 36 && s.startsWith("0000") && s.endsWith("-0000-1000-8000-00805f9b34fb")) {
            return s.substring(4, 8);
        }
        return s;
    }

    public static String expandFullUuid(String normOrFull) {
        String n = normUuid(normOrFull);
        if (n.length() == 4) {
            return "0000" + n + "-0000-1000-8000-00805f9b34fb";
        }
        return n;
    }

    /**
     * Hardware safety check: identifies LNEX BVM02 12V battery sensors so we NEVER pair
     * or write to BVM02's `0xFFF1` firmware characteristic.
     */
    public static boolean isLikelyBvm02Device(String localName) {
        if (localName == null) {
            return false;
        }
        String lower = localName.trim().toLowerCase(Locale.US);
        for (int i = 0; i < KNOWN_BVM02_NAME_TOKENS.length; i++) {
            if (lower.contains(KNOWN_BVM02_NAME_TOKENS[i])) {
                return true;
            }
        }
        return false;
    }

    public static boolean isKnownObdAdapterName(String localName) {
        if (localName == null || isLikelyBvm02Device(localName)) {
            return false;
        }
        String lower = localName.trim().toLowerCase(Locale.US);
        for (int i = 0; i < KNOWN_OBD_NAME_TOKENS.length; i++) {
            if (lower.contains(KNOWN_OBD_NAME_TOKENS[i])) {
                return true;
            }
        }
        return false;
    }

    public static boolean isLikelyObdAdapter(String localName, List<String> serviceUuids) {
        if (isLikelyBvm02Device(localName)) {
            return false;
        }
        if (isKnownObdAdapterName(localName)) {
            return true;
        }
        if (serviceUuids != null) {
            for (int i = 0; i < serviceUuids.size(); i++) {
                String norm = normUuid(serviceUuids.get(i));
                if (UUID_ISSC_SERVICE.equals(norm)
                        || UUID_NUS_SERVICE.equals(norm)
                        || UUID_VLINK_SERVICE.equals(norm)
                        || "18f0".equals(norm)
                        || "ffe0".equals(norm)
                        || "ffe5".equals(norm)
                        || "ae00".equals(norm)
                        || "ae30".equals(norm)
                        || "e010".equals(norm)
                        || "fff0".equals(norm)) {
                    return true;
                }
            }
        }
        return false;
    }

    /**
     * Returns true when a discovered GATT characteristic table matches the LNEX BVM02 12V battery
     * sensor signature (`fff4` NOTIFY/INDICATE paired with read-only `fff1`).
     */
    public static boolean isBvm02GattSignature(Map<String, Integer> charPropsByUuid) {
        if (charPropsByUuid == null || charPropsByUuid.isEmpty()) {
            return false;
        }
        Integer pFff1 = null;
        Integer pFff4 = null;
        for (Map.Entry<String, Integer> e : charPropsByUuid.entrySet()) {
            if (e.getKey() == null || e.getValue() == null) continue;
            String norm = normUuid(e.getKey());
            if ("fff1".equals(norm)) pFff1 = e.getValue();
            else if ("fff4".equals(norm)) pFff4 = e.getValue();
        }
        boolean hasBvmCmdNotify = pFff4 != null && (pFff4.intValue() & (PROP_NOTIFY | PROP_INDICATE)) != 0;
        if (!hasBvmCmdNotify) {
            return false;
        }
        boolean fff1Active = pFff1 != null
                && (pFff1.intValue() & (PROP_NOTIFY | PROP_INDICATE | PROP_WRITE | PROP_WRITE_NO_RESP)) != 0;
        return !fff1Active;
    }

    /**
     * Resolves candidate ELM327 GATT notify/write characteristic pairs from `GATT_READY`,
     * strictly rejecting LNEX BVM02 battery sensors (`fff4` NOTIFY with read-only `fff1`).
     */
    public static List<GattBinding> resolveAdapterBindings(Map<String, Integer> charPropsByUuid) {
        if (charPropsByUuid == null || charPropsByUuid.isEmpty()) {
            return Collections.emptyList();
        }
        Map<String, Integer> normProps = new LinkedHashMap<String, Integer>();
        for (Map.Entry<String, Integer> e : charPropsByUuid.entrySet()) {
            if (e.getKey() != null && e.getValue() != null) {
                normProps.put(normUuid(e.getKey()), e.getValue());
            }
        }

        if (isBvm02GattSignature(normProps)) {
            return Collections.emptyList();
        }
        Integer pFff4 = normProps.get("fff4");
        boolean hasBvmCmdNotify = pFff4 != null && (pFff4.intValue() & (PROP_NOTIFY | PROP_INDICATE)) != 0;

        List<GattBinding> out = new ArrayList<GattBinding>();
        Set<String> seenPairs = new HashSet<String>();

        addCandidateIfValid(out, seenPairs, normProps, "FFF0 (Veepeak BLE)", "fff1", "fff2");
        addCandidateIfValid(out, seenPairs, normProps, "18F0 (Dual-Mode BLE)", "2af0", "2af1");
        addCandidateIfValid(out, seenPairs, normProps, "18F0 Reversed", "2af1", "2af0");
        if (!hasBvmCmdNotify) {
            addCandidateIfValid(out, seenPairs, normProps, "FFF0 Reversed", "fff2", "fff1");
        }
        addCandidateIfValid(out, seenPairs, normProps, "ISSC UART", UUID_ISSC_NOTIFY, UUID_ISSC_WRITE);
        addCandidateIfValid(out, seenPairs, normProps, "ISSC Reversed", UUID_ISSC_WRITE, UUID_ISSC_NOTIFY);
        addCandidateIfValid(out, seenPairs, normProps, "ISSC AirPatch", UUID_ISSC_AIRPATCH, UUID_ISSC_AIRPATCH);
        addCandidateIfValid(out, seenPairs, normProps, "Nordic NUS", UUID_NUS_NOTIFY, UUID_NUS_WRITE);
        addCandidateIfValid(out, seenPairs, normProps, "FFE0/FFE5 UART", "ffe4", "ffe9");
        addCandidateIfValid(out, seenPairs, normProps, "FFE0 Dual-Char", "ffe1", "ffe2");
        addCandidateIfValid(out, seenPairs, normProps, "FFE0 Reversed", "ffe2", "ffe1");
        addCandidateIfValid(out, seenPairs, normProps, "FFE0 Single-Char", "ffe1", "ffe1");
        addCandidateIfValid(out, seenPairs, normProps, "Vlink BLE UART", UUID_VLINK_RW_NOT, UUID_VLINK_RW_NOT);
        if (!hasBvmCmdNotify) {
            addCandidateIfValid(out, seenPairs, normProps, "FFF0 Single-Char (FFF1)", "fff1", "fff1");
            addCandidateIfValid(out, seenPairs, normProps, "FFF0 Single-Char (FFF2)", "fff2", "fff2");
        }
        addCandidateIfValid(out, seenPairs, normProps, "18F0 Single-Char (2AF0)", "2af0", "2af0");
        addCandidateIfValid(out, seenPairs, normProps, "AE00 BLE UART", "ae02", "ae01");
        addCandidateIfValid(out, seenPairs, normProps, "AE00 Reversed", "ae01", "ae02");

        return Collections.unmodifiableList(out);
    }

    private static void addCandidateIfValid(
            List<GattBinding> out,
            Set<String> seenPairs,
            Map<String, Integer> normProps,
            String profileName,
            String notifyNorm,
            String writeNorm) {
        Integer pnObj = normProps.get(notifyNorm);
        Integer pwObj = normProps.get(writeNorm);
        if (pnObj == null || pwObj == null) return;
        int pn = pnObj.intValue();
        int pw = pwObj.intValue();
        if ((pn & (PROP_NOTIFY | PROP_INDICATE)) == 0) return;
        if ((pw & (PROP_WRITE | PROP_WRITE_NO_RESP)) == 0) return;
        if (!seenPairs.add(notifyNorm + "->" + writeNorm)) return;
        boolean wnr = (pw & PROP_WRITE_NO_RESP) != 0;
        out.add(new GattBinding(profileName, expandFullUuid(notifyNorm), expandFullUuid(writeNorm), wnr, pw));
    }

    /**
     * Strict read-only safety guardrail: blocks VIN queries (`0902` / `22F190`) and any UDS write/routine
     * service, allowing only `AT*` setup commands and read-only `22BC06` IGMP brake-lamp polling.
     */
    public static boolean isSafeCommand(String cmd) {
        if (cmd == null) return false;
        String norm = stripSpacesUpper(cmd);
        if (norm.isEmpty()) return false;
        if (norm.startsWith("0902") || norm.startsWith("22F190") || norm.startsWith("1A90")) {
            return false;
        }
        if (norm.startsWith("AT")) {
            return true;
        }
        return CMD_IGMP_BRAKE_LAMP.equals(norm);
    }

    /**
     * Strict read-only allowlist for background interleaved aux-OBD ground-truth telemetry.
     * Permits ONLY the 3 verified E-GMP UDS {@code 0x22} reads (BMS {@code 7E4/220101},
     * IEB {@code 7D1/220104}, ADAS/IMU {@code 730/22F010}), their exact {@code ATSH}/{@code ATCRA}
     * selectors, and {@code ATSH770}/{@code ATCRA778} restoration. Blocks VIN, writes, sessions,
     * routines, KWP {@code 0x21}, resets, and all other commands.
     */
    public static boolean isSafeAuxTelemetryCommand(String cmd) {
        if (cmd == null) return false;
        String norm = stripSpacesUpper(cmd);
        return "ATSH7E4".equals(norm)
                || "ATCRA7EC".equals(norm)
                || CMD_AUX_BMS_220101.equals(norm)
                || "ATSH7D1".equals(norm)
                || "ATCRA7D9".equals(norm)
                || CMD_AUX_IEB_220104.equals(norm)
                || "ATSH730".equals(norm)
                || "ATCRA738".equals(norm)
                || CMD_AUX_IMU_22F010.equals(norm)
                || "ATSH770".equals(norm)
                || "ATCRA778".equals(norm);
    }

    /**
     * Returns true when a 16-bit UDS Service {@code 0x22} ReadDataByIdentifier DID is safe to read
     * during on-car regen/Auto-Hold/SCC discovery. Strictly excludes the ISO 14229 ECU identification
     * range ({@code 0xF100..0xF1FF}, including VIN {@code 0xF190} and ECU serial {@code 0xF18C}).
     */
    public static boolean isSafeProbeDid(int did) {
        if (did < 0 || did > 0xFFFF) {
            return false;
        }
        // Block ISO 14229 identification / VIN / serial range (F100..F1FF)
        if ((did & 0xFF00) == 0xF100) {
            return false;
        }
        return true;
    }

    /**
     * Returns true when an 8-bit KWP2000 Service {@code 0x21} ReadDataByLocalIdentifier LID is safe
     * to read. Strictly limits to {@code 0x01..0x7F}, excluding {@code 0x80..0xFF} identification /
     * VIN / serial blocks.
     */
    public static boolean isSafeKwp21Lid(int lid) {
        return lid >= 0x01 && lid <= 0x7F;
    }

    /**
     * Strict read-only guardrail for the on-car OBD UDS/KWP diff probe.
     * Allows ONLY:
     *  - Explicit ELM327 diagnostic header/filter/timing commands ({@code ATSH7xx}, {@code ATCRA7xx},
     *    {@code ATSTxx}, {@code ATCAF1}, {@code ATCFC1}, {@code ATH1}, {@code ATS0}, {@code ATL0},
     *    {@code ATE0}, {@code ATAT1}, {@code ATI})
     *  - 6-hex-char UDS {@code 0x22} ReadDataByIdentifier queries ({@code 22XXXX}) passing
     *    {@link #isSafeProbeDid(int)}
     *  - 4-hex-char KWP2000 {@code 0x21} ReadDataByLocalIdentifier queries ({@code 21XX}) passing
     *    {@link #isSafeKwp21Lid(int)}
     *
     * Blocks all writes ({@code 2E}, {@code 3B}), IOControl ({@code 2F}, {@code 30}), routines
     * ({@code 31}), resets ({@code 11}), clear DTC ({@code 14}), session control ({@code 10}),
     * security access ({@code 27}), and VIN/ID reads ({@code 0902}, {@code 1A90}, {@code 2180..FF},
     * {@code 22F100..FF}).
     */
    public static boolean isSafeProbeCommand(String cmd) {
        if (cmd == null) return false;
        String norm = stripSpacesUpper(cmd);
        if (norm.isEmpty()) return false;
        if (norm.startsWith("AT")) {
            if ("ATI".equals(norm)
                    || "ATE0".equals(norm)
                    || "ATL0".equals(norm)
                    || "ATS0".equals(norm)
                    || "ATH1".equals(norm)
                    || "ATCAF1".equals(norm)
                    || "ATCFC1".equals(norm)
                    || "ATAT1".equals(norm)) {
                return true;
            }
            if (norm.startsWith("ATSH") && norm.length() == 7 && isAllHex(norm.substring(4))) {
                int id = Integer.parseInt(norm.substring(4), 16);
                return id >= 0x700 && id <= 0x7EF;
            }
            if (norm.startsWith("ATCRA") && norm.length() == 8 && isAllHex(norm.substring(5))) {
                int id = Integer.parseInt(norm.substring(5), 16);
                return id >= 0x700 && id <= 0x7FF;
            }
            if (norm.startsWith("ATST") && norm.length() == 6 && isAllHex(norm.substring(4))) {
                int st = Integer.parseInt(norm.substring(4), 16);
                return st >= 0x05 && st <= 0xFF;
            }
            return false;
        }
        if (norm.length() == 6 && norm.startsWith("22") && isAllHex(norm)) {
            int did = Integer.parseInt(norm.substring(2), 16);
            return isSafeProbeDid(did);
        }
        if (norm.length() == 4 && norm.startsWith("21") && isAllHex(norm)) {
            int lid = Integer.parseInt(norm.substring(2), 16);
            return isSafeKwp21Lid(lid);
        }
        return false;
    }

    /**
     * Decoded result of a single read-only UDS {@code 0x22} or KWP {@code 0x21} query.
     */
    public static final class Uds22Result {
        public enum Kind {
            POSITIVE,
            NEGATIVE_NRC,
            ALL_AA_PADDING,
            NO_DATA
        }

        public final Kind kind;
        public final int canId;
        public final int nrc;
        public final byte[] payload; // UDS: [0x62, didHi, didLo, data...]; KWP21: [0x61, lid, data...]

        public Uds22Result(Kind kind, int canId, int nrc, byte[] payload) {
            this.kind = kind;
            this.canId = canId;
            this.nrc = nrc;
            this.payload = payload;
        }
    }

    /**
     * Decodes a raw ELM327 response to a UDS {@code 22XXXX} query for a specific expected RX CAN ID
     * and 16-bit DID, distinguishing positive {@code 62 XX YY ...} payloads, UDS negative responses
     * ({@code 7F 22 <NRC>} — proving the ECU is awake on the bus), asleep all-{@code 0xAA} padding,
     * and {@code NO DATA} / timeout.
     */
    public static Uds22Result decodeUds22Response(String rawResponse, int expectedRxCanId, int expectedDid) {
        if (rawResponse == null || isErrorOrNoData(rawResponse)) {
            return new Uds22Result(Uds22Result.Kind.NO_DATA, -1, -1, null);
        }
        List<IsoTpMessage> msgs = parseIsoTpMessages(rawResponse, true);
        if (msgs.isEmpty()) {
            msgs = parseIsoTpMessages(rawResponse, false);
        }
        int didHi = (expectedDid >>> 8) & 0xFF;
        int didLo = expectedDid & 0xFF;
        int firstNrc = -1;
        int firstNrcCanId = -1;
        boolean sawAllAa = false;

        for (int i = 0; i < msgs.size(); i++) {
            IsoTpMessage m = msgs.get(i);
            if (m == null || m.payload == null || m.payload.length < 3) {
                continue;
            }
            if (expectedRxCanId > 0 && m.canId != -1 && m.canId != expectedRxCanId) {
                continue;
            }
            byte[] u = m.payload;
            int sid = u[0] & 0xFF;
            if (sid == 0x62 && (u[1] & 0xFF) == didHi && (u[2] & 0xFF) == didLo) {
                if (u.length <= 3) {
                    continue;
                }
                int dataLen = u.length - 3;
                if (dataLen >= 4) {
                    boolean allAa = true;
                    for (int k = 3; k < u.length; k++) {
                        if ((u[k] & 0xFF) != 0xAA) {
                            allAa = false;
                            break;
                        }
                    }
                    if (allAa) {
                        sawAllAa = true;
                        continue;
                    }
                }
                byte[] copy = new byte[u.length];
                System.arraycopy(u, 0, copy, 0, u.length);
                return new Uds22Result(Uds22Result.Kind.POSITIVE, m.canId, -1, copy);
            }
            if (sid == 0x7F && (u[1] & 0xFF) == 0x22 && firstNrc < 0) {
                firstNrc = u[2] & 0xFF;
                firstNrcCanId = m.canId;
            }
        }
        if (firstNrc >= 0) {
            return new Uds22Result(Uds22Result.Kind.NEGATIVE_NRC, firstNrcCanId, firstNrc, null);
        }
        if (sawAllAa) {
            return new Uds22Result(Uds22Result.Kind.ALL_AA_PADDING, expectedRxCanId, -1, null);
        }
        return new Uds22Result(Uds22Result.Kind.NO_DATA, -1, -1, null);
    }

    /**
     * Decodes a raw ELM327 response to a read-only KWP2000 {@code 21XX} query, matching positive
     * {@code 61 XX ...} payloads and {@code 7F 21 <NRC>} negative responses.
     */
    public static Uds22Result decodeKwp21Response(String rawResponse, int expectedRxCanId, int expectedLid) {
        if (rawResponse == null || isErrorOrNoData(rawResponse)) {
            return new Uds22Result(Uds22Result.Kind.NO_DATA, -1, -1, null);
        }
        List<IsoTpMessage> msgs = parseIsoTpMessages(rawResponse, true);
        if (msgs.isEmpty()) {
            msgs = parseIsoTpMessages(rawResponse, false);
        }
        int lid = expectedLid & 0xFF;
        int firstNrc = -1;
        int firstNrcCanId = -1;
        boolean sawAllAa = false;

        for (int i = 0; i < msgs.size(); i++) {
            IsoTpMessage m = msgs.get(i);
            if (m == null || m.payload == null || m.payload.length < 3) {
                continue;
            }
            if (expectedRxCanId > 0 && m.canId != -1 && m.canId != expectedRxCanId) {
                continue;
            }
            byte[] u = m.payload;
            int sid = u[0] & 0xFF;
            if (sid == 0x61 && (u[1] & 0xFF) == lid) {
                int dataLen = u.length - 2;
                if (dataLen >= 4) {
                    boolean allAa = true;
                    for (int k = 2; k < u.length; k++) {
                        if ((u[k] & 0xFF) != 0xAA) {
                            allAa = false;
                            break;
                        }
                    }
                    if (allAa) {
                        sawAllAa = true;
                        continue;
                    }
                }
                byte[] copy = new byte[u.length];
                System.arraycopy(u, 0, copy, 0, u.length);
                return new Uds22Result(Uds22Result.Kind.POSITIVE, m.canId, -1, copy);
            }
            if (sid == 0x7F && (u[1] & 0xFF) == 0x21 && firstNrc < 0) {
                firstNrc = u[2] & 0xFF;
                firstNrcCanId = m.canId;
            }
        }
        if (firstNrc >= 0) {
            return new Uds22Result(Uds22Result.Kind.NEGATIVE_NRC, firstNrcCanId, firstNrc, null);
        }
        if (sawAllAa) {
            return new Uds22Result(Uds22Result.Kind.ALL_AA_PADDING, expectedRxCanId, -1, null);
        }
        return new Uds22Result(Uds22Result.Kind.NO_DATA, -1, -1, null);
    }

    public static List<byte[]> encodeCommandChunks(String command, int maxChunkBytes) {
        List<byte[]> chunks = new ArrayList<byte[]>();
        if (command == null) return chunks;
        byte[] raw = (command.trim() + "\r").getBytes(ASCII);
        int limit = Math.max(1, maxChunkBytes);
        for (int off = 0; off < raw.length; off += limit) {
            int len = Math.min(limit, raw.length - off);
            byte[] part = new byte[len];
            System.arraycopy(raw, off, part, 0, len);
            chunks.add(part);
        }
        return chunks;
    }

    public static String cleanAdapterVersion(String raw) {
        if (raw == null) return "";
        String s = raw.replace('\r', ' ').replace('\n', ' ').trim();
        while (s.regionMatches(true, 0, "ATI ", 0, 4) || s.regionMatches(true, 0, "ATZ ", 0, 4)) {
            s = s.substring(4).trim();
        }
        if ("ATI".equalsIgnoreCase(s) || "ATZ".equalsIgnoreCase(s)) {
            return "";
        }
        s = s.replaceAll("\\s{2,}", " ").trim();
        return s.length() > 28 ? s.substring(0, 28).trim() : s;
    }

    public static boolean isErrorOrNoData(String rawResponse) {
        if (rawResponse == null) return true;
        String up = rawResponse.toUpperCase(Locale.US);
        return up.contains("NO DATA")
                || up.contains("UNABLE TO CONNECT")
                || up.contains("CAN ERROR")
                || up.contains("BUS INIT: ...ERROR")
                || up.contains("STOPPED")
                || up.trim().equals("?");
    }

    /**
     * Decodes a raw ELM327 `22BC06` response block into an {@link IgmpBrakeReading},
     * or returns {@code null} if no valid positive `62 BC 06` payload is present.
     */
    public static IgmpBrakeReading decodeIgmpBrakeResponse(String rawResponse) {
        if (rawResponse == null || isErrorOrNoData(rawResponse)) {
            return null;
        }
        List<IsoTpMessage> msgs = parseIsoTpMessages(rawResponse, true);
        if (msgs.isEmpty()) {
            msgs = parseIsoTpMessages(rawResponse, false);
        }
        return decodeIgmpBrakeLamp(msgs);
    }

    public static IgmpBrakeReading decodeIgmpBrakeLamp(List<IsoTpMessage> msgs) {
        if (msgs == null || msgs.isEmpty()) {
            return null;
        }
        for (int i = 0; i < msgs.size(); i++) {
            IsoTpMessage m = msgs.get(i);
            if (m == null || m.payload == null || m.payload.length < 8) {
                continue;
            }
            if (m.canId != -1 && m.canId != IGMP_RX_CAN_ID) {
                continue;
            }
            byte[] u = m.payload;
            if ((u[0] & 0xFF) != 0x62 || (u[1] & 0xFF) != 0xBC || (u[2] & 0xFF) != 0x06) {
                continue;
            }
            // Reject asleep/placeholder IGMP frames filled with 0xAA padding (evDash IGMP guard)
            boolean allAa = true;
            for (int k = 3; k <= 7; k++) {
                if ((u[k] & 0xFF) != 0xAA) {
                    allAa = false;
                    break;
                }
            }
            if (allAa) {
                continue;
            }
            int rawCode = u[7] & 0xFF;
            boolean lit = (rawCode != 0);
            boolean pedalBit = (rawCode & 0x01) != 0;
            return new IgmpBrakeReading(rawCode, lit, pedalBit, bytesToHex(u));
        }
        return null;
    }

    /**
     * Decodes a raw ELM327 response to E-GMP BMS {@code 7E4 -> 7EC / 220101}, returning
     * {@code null} on timeout, NRC, asleep {@code 0xAA} padding, or truncated payload.
     */
    public static AuxBmsReading decodeBms220101(String rawResponse) {
        Uds22Result res = decodeUds22Response(rawResponse, AUX_BMS_RX_CAN_ID, 0x0101);
        if (res.kind != Uds22Result.Kind.POSITIVE || res.payload == null || res.payload.length < 60) {
            return null;
        }
        byte[] u = res.payload;
        int curRaw = (short) (((u[13] & 0xFF) << 8) | (u[14] & 0xFF));
        int voltRaw = ((u[15] & 0xFF) << 8) | (u[16] & 0xFF);
        float hvCurrentA = curRaw / 10.0f;
        float hvVoltageV = voltRaw / 10.0f;
        float hvPowerKw = (hvCurrentA * hvVoltageV) / 1000.0f;
        int motor1Rpm = (short) (((u[56] & 0xFF) << 8) | (u[57] & 0xFF));
        int motor2Rpm = (short) (((u[58] & 0xFF) << 8) | (u[59] & 0xFF));
        return new AuxBmsReading(hvCurrentA, hvVoltageV, hvPowerKw, motor1Rpm, motor2Rpm);
    }

    /**
     * Decodes a raw ELM327 response to E-GMP IEB {@code 7D1 -> 7D9 / 220104}, returning
     * {@code null} on timeout, NRC, asleep {@code 0xAA} padding, or truncated payload.
     */
    public static AuxIebReading decodeIeb220104(String rawResponse) {
        Uds22Result res = decodeUds22Response(rawResponse, AUX_IEB_RX_CAN_ID, 0x0104);
        if (res.kind != Uds22Result.Kind.POSITIVE || res.payload == null || res.payload.length < 43) {
            return null;
        }
        byte[] u = res.payload;
        int caliperRaw = ((u[19] & 0xFF) << 8) | (u[20] & 0xFF);
        boolean autoHoldArmed = (u[25] & 0x02) != 0;
        boolean pedalSwitch = (u[26] & 0x04) != 0;
        boolean standstillHoldFlag = (u[27] & 0x01) != 0;
        int pedalRaw = ((u[41] & 0xFF) << 8) | (u[42] & 0xFF);
        return new AuxIebReading(autoHoldArmed, standstillHoldFlag, pedalSwitch, caliperRaw, pedalRaw);
    }

    /**
     * Decodes a raw ELM327 response to E-GMP ADAS/IMU {@code 730 -> 738 / 22F010}, returning
     * {@code null} on timeout, NRC, asleep {@code 0xAA} padding, or truncated payload.
     */
    public static AuxImuReading decodeImu22F010(String rawResponse) {
        Uds22Result res = decodeUds22Response(rawResponse, AUX_IMU_RX_CAN_ID, 0xF010);
        if (res.kind != Uds22Result.Kind.POSITIVE || res.payload == null || res.payload.length < 23) {
            return null;
        }
        byte[] u = res.payload;
        int axRaw = (((u[18] & 0xFF) << 8) | (u[17] & 0xFF)) - 32768;
        int ayRaw = (((u[20] & 0xFF) << 8) | (u[19] & 0xFF)) - 32768;
        int azRaw = (((u[22] & 0xFF) << 8) | (u[21] & 0xFF)) - 32768;
        return new AuxImuReading(axRaw, ayRaw, azRaw);
    }

    private static final class MultiFrameBuilder {
        final int canId;
        final int expectedLen;
        final byte[] buf;
        int offset;

        MultiFrameBuilder(int canId, int expectedLen) {
            this.canId = canId;
            this.expectedLen = expectedLen;
            this.buf = new byte[expectedLen];
        }

        void append(byte[] src, int srcOff, int len) {
            int copy = Math.min(len, expectedLen - offset);
            if (copy > 0) {
                System.arraycopy(src, srcOff, buf, offset, copy);
                offset += copy;
            }
        }

        boolean isComplete() {
            return offset >= expectedLen;
        }
    }

    public static List<IsoTpMessage> parseIsoTpMessages(String rawResponse, boolean headersExpected) {
        List<IsoTpMessage> out = new ArrayList<IsoTpMessage>();
        if (rawResponse == null || rawResponse.trim().isEmpty()) {
            return out;
        }
        Map<Integer, MultiFrameBuilder> builders = new LinkedHashMap<Integer, MultiFrameBuilder>();
        String[] rawLines = rawResponse.split("[\\r\\n]+");
        for (int idx = 0; idx < rawLines.length; idx++) {
            String line = rawLines[idx].trim();
            if (line.isEmpty()) continue;
            String upper = line.toUpperCase(Locale.US);
            String compact = stripSpacesUpper(upper);
            if (upper.startsWith("SEARCHING")
                    || upper.startsWith("AT")
                    || upper.startsWith("22BC06")
                    || (((compact.length() == 6 && compact.startsWith("22"))
                                    || (compact.length() == 4 && compact.startsWith("21")))
                            && isAllHex(compact)
                            && !builders.containsKey(Integer.valueOf(-1)))
                    || upper.equals("OK")
                    || upper.contains("NO DATA")
                    || upper.contains("STOPPED")
                    || upper.contains("ERROR")
                    || upper.equals("?")) {
                continue;
            }
            if (!headersExpected && compact.length() == 3 && isAllHex(compact) && line.indexOf(':') < 0) {
                int expected = Integer.parseInt(compact, 16);
                if (expected > 0 && expected <= 4095) {
                    builders.put(Integer.valueOf(-1), new MultiFrameBuilder(-1, expected));
                }
                continue;
            }

            int colon = compact.indexOf(':');
            if (colon > 0 && colon <= 2) {
                String hexPart = compact.substring(colon + 1);
                if (!isAllHex(hexPart) || (hexPart.length() & 1) != 0) continue;
                byte[] chunk = hexToBytes(hexPart);
                MultiFrameBuilder b = builders.get(Integer.valueOf(-1));
                if (b != null && chunk != null) {
                    b.append(chunk, 0, chunk.length);
                    if (b.isComplete()) {
                        out.add(new IsoTpMessage(-1, b.buf));
                        builders.remove(Integer.valueOf(-1));
                    }
                }
                continue;
            }

            if (!isAllHex(compact)) {
                continue;
            }

            int canId = -1;
            String frameHex = compact;
            if (headersExpected && compact.length() >= 5 && (compact.length() % 2 == 1)) {
                canId = Integer.parseInt(compact.substring(0, 3), 16);
                frameHex = compact.substring(3);
            } else if (!headersExpected && (compact.length() % 2 == 0)) {
                canId = -1;
                frameHex = compact;
            } else if (compact.length() >= 5 && (compact.length() % 2 == 1)) {
                canId = Integer.parseInt(compact.substring(0, 3), 16);
                frameHex = compact.substring(3);
            } else {
                continue;
            }

            byte[] frame = hexToBytes(frameHex);
            if (frame == null || frame.length == 0) continue;

            if (canId == -1 && !headersExpected) {
                int firstByte = frame[0] & 0xFF;
                if (firstByte >= 0x41 && firstByte <= 0x7F && frame.length <= 8) {
                    if (!isResponsePending(frame, 0, frame.length)) {
                        out.add(new IsoTpMessage(-1, frame));
                    }
                    continue;
                }
            }

            int pciType = (frame[0] & 0xF0) >>> 4;
            if (pciType == 0) {
                int sfLen = frame[0] & 0x0F;
                if (sfLen <= 0 || sfLen > frame.length - 1) continue;
                if (isResponsePending(frame, 1, sfLen)) continue;
                byte[] payload = new byte[sfLen];
                System.arraycopy(frame, 1, payload, 0, sfLen);
                out.add(new IsoTpMessage(canId, payload));
            } else if (pciType == 1) {
                if (frame.length < 3) continue;
                int totalLen = ((frame[0] & 0x0F) << 8) | (frame[1] & 0xFF);
                if (totalLen <= 0 || totalLen > 4095) continue;
                MultiFrameBuilder mfb = new MultiFrameBuilder(canId, totalLen);
                mfb.append(frame, 2, frame.length - 2);
                if (mfb.isComplete()) {
                    out.add(new IsoTpMessage(canId, mfb.buf));
                } else {
                    builders.put(Integer.valueOf(canId), mfb);
                }
            } else if (pciType == 2) {
                MultiFrameBuilder mfb = builders.get(Integer.valueOf(canId));
                if (mfb == null || frame.length < 2) continue;
                mfb.append(frame, 1, frame.length - 1);
                if (mfb.isComplete()) {
                    if (!isResponsePending(mfb.buf, 0, mfb.buf.length)) {
                        out.add(new IsoTpMessage(canId, mfb.buf));
                    }
                    builders.remove(Integer.valueOf(canId));
                }
            }
        }
        return out;
    }

    private static boolean isResponsePending(byte[] buf, int off, int len) {
        return len >= 3 && (buf[off] & 0xFF) == 0x7F && (buf[off + 2] & 0xFF) == 0x78;
    }

    public static String stripSpacesUpper(String s) {
        if (s == null) return "";
        StringBuilder sb = new StringBuilder(s.length());
        for (int i = 0; i < s.length(); i++) {
            char c = s.charAt(i);
            if (c != ' ' && c != '\t' && c != '\r' && c != '\n') {
                sb.append(Character.toUpperCase(c));
            }
        }
        return sb.toString();
    }

    public static boolean isAllHex(String s) {
        if (s == null || s.isEmpty()) return false;
        for (int i = 0; i < s.length(); i++) {
            char c = s.charAt(i);
            boolean ok = (c >= '0' && c <= '9') || (c >= 'A' && c <= 'F') || (c >= 'a' && c <= 'f');
            if (!ok) return false;
        }
        return true;
    }

    public static byte[] hexToBytes(String hex) {
        if (hex == null || (hex.length() & 1) != 0) return null;
        int len = hex.length() / 2;
        byte[] out = new byte[len];
        for (int i = 0; i < len; i++) {
            int hi = Character.digit(hex.charAt(i * 2), 16);
            int lo = Character.digit(hex.charAt(i * 2 + 1), 16);
            if (hi < 0 || lo < 0) return null;
            out[i] = (byte) ((hi << 4) | lo);
        }
        return out;
    }

    public static String bytesToHex(byte[] data) {
        if (data == null || data.length == 0) return "";
        char[] hexChars = "0123456789ABCDEF".toCharArray();
        char[] out = new char[data.length * 2];
        for (int i = 0; i < data.length; i++) {
            int v = data[i] & 0xFF;
            out[i * 2] = hexChars[v >>> 4];
            out[i * 2 + 1] = hexChars[v & 0x0F];
        }
        return new String(out);
    }
}
