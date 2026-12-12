package dev.lemoyne.brakeindicator;

import org.json.JSONObject;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileInputStream;
import java.io.InputStreamReader;
import java.lang.reflect.Method;
import java.net.Inet4Address;
import java.net.InetAddress;
import java.net.NetworkInterface;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Enumeration;
import java.util.List;
import java.util.Locale;

/**
 * Resolves the head unit's live outbound route across HMG-API Home Wi-Fi ({@code table 95} on
 * {@code wlan0}, via {@code /data/hmgapi/public/wifi.json} and {@code ip rule 904/905}), stock
 * Wi-Fi, and OEM {@code rmnet*} LTE (including QMI RIL {@code /32} carrier DNS host-route discovery
 * when Android 4.4's {@code netd} resolver has been flushed).
 */
public final class NetworkRouteResolver {

    public static final String MOD_ID = "brake-indicator-gen5w";
    public static final String WIFI_JSON_PATH = "/data/hmgapi/public/wifi.json";
    public static final String OPENLINK_NET_JSON_PATH = "/data/hmgapi/public/openlink-net.json";
    public static final String MODS_NET_TXT_PATH = "/data/hmgapi/state/mods-net.txt";
    public static final String CELL_DNS_TXT_PATH = "/data/hmgapi/public/cell-dns.txt";

    public static final class RouteSnapshot {
        public final AutoExportCoordinator.TransportInfo transport;
        public final boolean isHomeWifi;
        public final String iface;
        public final String wlan0Ip;
        public final List<String> wlan0Dns;
        public final boolean cellularAllowed;
        public final boolean hasCellularFallback;

        public RouteSnapshot(
                AutoExportCoordinator.TransportInfo transport,
                boolean isHomeWifi,
                String iface,
                String wlan0Ip,
                List<String> wlan0Dns,
                boolean hasCellularFallback) {
            this(transport, isHomeWifi, iface, wlan0Ip, wlan0Dns, true, hasCellularFallback);
        }

        public RouteSnapshot(
                AutoExportCoordinator.TransportInfo transport,
                boolean isHomeWifi,
                String iface,
                String wlan0Ip,
                List<String> wlan0Dns,
                boolean cellularAllowed,
                boolean hasCellularFallback) {
            this.transport = transport == null
                    ? new AutoExportCoordinator.TransportInfo(AutoExportCoordinator.TransportKind.NONE, "Offline")
                    : transport;
            this.isHomeWifi = isHomeWifi;
            this.iface = iface == null ? "" : iface;
            this.wlan0Ip = wlan0Ip == null ? "" : wlan0Ip;
            this.wlan0Dns = wlan0Dns == null
                    ? Collections.<String>emptyList()
                    : Collections.unmodifiableList(new ArrayList<String>(wlan0Dns));
            this.cellularAllowed = cellularAllowed;
            this.hasCellularFallback = hasCellularFallback;
        }

        public TlsHttpClient.BindOptions buildHomeWifiBindOptions(int dnsTimeoutMs) {
            if (!isHomeWifi) {
                return null;
            }
            if (wlan0Ip.isEmpty() || !HomeWifiDnsResolver.isIpv4Literal(wlan0Ip)) {
                // In HMG-API native "home" fwmark mode (0x2951), kernel marks UID traffic into table 95
                // and netd resolves via wlan0 even if wlan0Ip is not explicitly bound.
                return !cellularAllowed ? new TlsHttpClient.BindOptions(null, null, transport.label) : null;
            }
            try {
                InetAddress localAddr = InetAddress.getByName(wlan0Ip);
                HomeWifiDnsResolver resolver = wlan0Dns.isEmpty()
                        ? null
                        : new HomeWifiDnsResolver(localAddr, wlan0Dns, dnsTimeoutMs);
                return new TlsHttpClient.BindOptions(localAddr, resolver, transport.label);
            } catch (Exception e) {
                return null;
            }
        }
    }

    private NetworkRouteResolver() {}

    public static RouteSnapshot resolveActiveRoute() {
        String procText = readTextFileSafe(new File("/proc/net/route"));
        String wifiJson = readTextFileSafe(new File(WIFI_JSON_PATH));
        String netJson = readTextFileSafe(new File(OPENLINK_NET_JSON_PATH));
        String modsNetTxt = readTextFileSafe(new File(MODS_NET_TXT_PATH));
        String liveWlanIp = readInterfaceIpv4("wlan0");
        List<String> dhcpDns = new ArrayList<String>(4);
        addValidIp(dhcpDns, readSystemProp("dhcp.wlan0.dns1"));
        addValidIp(dhcpDns, readSystemProp("dhcp.wlan0.dns2"));
        addValidIp(dhcpDns, readSystemProp("dhcp.wlan0.gateway"));
        return evaluateRoute(procText, wifiJson, netJson, modsNetTxt, liveWlanIp, dhcpDns);
    }

    public static RouteSnapshot evaluateRoute(
            String procNetRouteText,
            String wifiJsonText,
            String openlinkNetJsonText,
            String liveWlan0Ip,
            List<String> extraWlan0Dns) {
        return evaluateRoute(procNetRouteText, wifiJsonText, openlinkNetJsonText, "", liveWlan0Ip, extraWlan0Dns);
    }

    public static RouteSnapshot evaluateRoute(
            String procNetRouteText,
            String wifiJsonText,
            String openlinkNetJsonText,
            String modsNetTxt,
            String liveWlan0Ip,
            List<String> extraWlan0Dns) {
        String hmgNetMode = extractModModeFromModsNet(modsNetTxt, MOD_ID);
        String daemonWlanIp = "";
        String daemonWifiState = "";
        boolean hasRule905Field = false;
        boolean rule905Active = true;
        List<String> dnsList = new ArrayList<String>(6);
        if (openlinkNetJsonText != null && !openlinkNetJsonText.trim().isEmpty()) {
            try {
                JSONObject netObj = new JSONObject(openlinkNetJsonText);
                if (hmgNetMode.isEmpty()) {
                    JSONObject modModes = netObj.optJSONObject("modModes");
                    if (modModes != null) {
                        hmgNetMode = modModes.optString(MOD_ID, "").trim().toLowerCase(Locale.US);
                    }
                    if (hmgNetMode.isEmpty()) {
                        hmgNetMode = netObj.optString("netMode", "").trim().toLowerCase(Locale.US);
                    }
                }
                daemonWlanIp = netObj.optString("wlan0Ip", "").trim();
                daemonWifiState = netObj.optString("homeWifiState", "").trim().toLowerCase(Locale.US);
                Object r905 = netObj.opt("rule905Active");
                if (r905 != null && r905 != JSONObject.NULL) {
                    hasRule905Field = true;
                    rule905Active = netObj.optBoolean("rule905Active", false);
                }
                addValidIp(dnsList, netObj.optString("wlan0Dns1", ""));
                addValidIp(dnsList, netObj.optString("wlan0Dns2", ""));
                addValidIp(dnsList, netObj.optString("wlan0Gw", ""));
            } catch (Exception ignored) {}
        }
        if (extraWlan0Dns != null) {
            for (int i = 0; i < extraWlan0Dns.size(); i++) {
                addValidIp(dnsList, extraWlan0Dns.get(i));
            }
        }

        boolean cellularAllowed = !"home".equals(hmgNetMode) && !"block".equals(hmgNetMode);
        boolean apHijacked = "ap_hijack".equals(daemonWifiState);
        String rawWlanIp = (liveWlan0Ip != null && !liveWlan0Ip.trim().isEmpty())
                ? liveWlan0Ip.trim()
                : daemonWlanIp;
        // Guard against Gen5W Mode 2 SoftAP fixed address 192.168.0.1 when SoftAP reclaims wlan0
        if ("192.168.0.1".equals(rawWlanIp)) {
            apHijacked = true;
        }
        String effectiveWlanIp;
        if (apHijacked || (cellularAllowed && hasRule905Field && !rule905Active)) {
            effectiveWlanIp = "";
        } else {
            effectiveWlanIp = rawWlanIp;
        }
        if (HomeWifiDnsResolver.isIpv4Literal(effectiveWlanIp)) {
            if (dnsList.isEmpty()) {
                int lastDot = effectiveWlanIp.lastIndexOf('.');
                if (lastDot > 0) {
                    addValidIp(dnsList, effectiveWlanIp.substring(0, lastDot + 1) + "1");
                }
            }
            // Append public resolvers last so wlan0-bound Home Wi-Fi DNS (table 95, 0 LTE bytes)
            // still succeeds if dhcp.wlan0.dns1 is empty and the LAN gateway does not proxy DNS.
            addValidIp(dnsList, "1.1.1.1");
            addValidIp(dnsList, "8.8.8.8");
        }

        String wifiState = "";
        int wifiRssi = 0;
        int wifiFreq = 0;
        if (wifiJsonText != null && !wifiJsonText.trim().isEmpty()) {
            try {
                JSONObject wObj = new JSONObject(wifiJsonText);
                wifiState = wObj.optString("state", "").trim().toLowerCase(Locale.US);
                wifiRssi = wObj.optInt("rssi", 0);
                wifiFreq = wObj.optInt("freq", 0);
            } catch (Exception ignored) {}
        }

        String bestIface = null;
        int bestMetric = Integer.MAX_VALUE;
        boolean hasCellRouteInMain = false;
        if (procNetRouteText != null && !procNetRouteText.isEmpty()) {
            String[] lines = procNetRouteText.split("\n");
            for (int i = 0; i < lines.length; i++) {
                String line = lines[i].trim();
                if (line.isEmpty() || line.startsWith("Iface")) continue;
                String[] cols = line.split("\\s+");
                if (cols.length < 4) continue;
                String iface = cols[0];
                String destHex = cols[1];
                String flagsHex = cols[3];
                if (!"00000000".equals(destHex) || "lo".equals(iface)) continue;
                int flags;
                try {
                    flags = Integer.parseInt(flagsHex, 16);
                } catch (NumberFormatException e) {
                    continue;
                }
                if ((flags & 0x1) == 0) continue;
                int metric = 0;
                if (cols.length >= 7) {
                    try {
                        metric = Integer.parseInt(cols[6]);
                    } catch (NumberFormatException ignored) {}
                }
                if (!isWifiIfaceName(iface)) {
                    hasCellRouteInMain = true;
                }
                if (bestIface == null || metric < bestMetric) {
                    bestIface = iface;
                    bestMetric = metric;
                }
            }
        }

        boolean hasCellBackup = hasCellRouteInMain && cellularAllowed;

        // 1. HMG-API Home Wi-Fi is up (table 95)
        if ("up".equals(wifiState) && !apHijacked && (!effectiveWlanIp.isEmpty() || "home".equals(hmgNetMode))) {
            String label = formatHomeWifiLabel(wifiRssi, wifiFreq);
            return new RouteSnapshot(
                    new AutoExportCoordinator.TransportInfo(AutoExportCoordinator.TransportKind.WIFI, label),
                    true,
                    "wlan0",
                    effectiveWlanIp,
                    dnsList,
                    cellularAllowed,
                    hasCellBackup);
        }

        // 2. Stock Wi-Fi default route in main table
        if (bestIface != null && isWifiIfaceName(bestIface)) {
            return new RouteSnapshot(
                    new AutoExportCoordinator.TransportInfo(
                            AutoExportCoordinator.TransportKind.WIFI, "Wi-Fi (" + bestIface + ")"),
                    false,
                    bestIface,
                    effectiveWlanIp,
                    dnsList,
                    cellularAllowed,
                    hasCellBackup);
        }

        // 3. Cellular default route in main table
        if (bestIface != null && cellularAllowed) {
            return new RouteSnapshot(
                    new AutoExportCoordinator.TransportInfo(
                            AutoExportCoordinator.TransportKind.CELLULAR, "LTE (" + bestIface + ")"),
                    false,
                    bestIface,
                    "",
                    Collections.<String>emptyList(),
                    true,
                    true);
        }

        String offlineLabel = (!cellularAllowed && "home".equals(hmgNetMode))
                ? "Offline (Home Wi-Fi only)"
                : "Offline";
        return new RouteSnapshot(
                new AutoExportCoordinator.TransportInfo(AutoExportCoordinator.TransportKind.NONE, offlineLabel),
                false,
                "",
                "",
                Collections.<String>emptyList(),
                cellularAllowed,
                false);
    }

    static String extractModModeFromModsNet(String modsNetTxt, String targetModId) {
        if (modsNetTxt == null || modsNetTxt.isEmpty() || targetModId == null || targetModId.isEmpty()) {
            return "";
        }
        String[] lines = modsNetTxt.split("\n");
        for (int i = 0; i < lines.length; i++) {
            String line = lines[i].trim();
            int sp = line.indexOf(' ');
            if (sp <= 0 || sp >= line.length() - 1) continue;
            String mode = line.substring(0, sp).trim().toLowerCase(Locale.US);
            String id = line.substring(sp + 1).trim();
            if (targetModId.equals(id) && ("home".equals(mode) || "allow".equals(mode) || "block".equals(mode))) {
                return mode;
            }
        }
        return "";
    }

    static List<String> selectFastCellularProbeServers(List<String> fullChain) {
        if (fullChain == null || fullChain.isEmpty()) {
            return Collections.emptyList();
        }
        List<String> ordered = new ArrayList<String>(fullChain.size());
        addValidIp(ordered, fullChain.get(0));
        if (fullChain.contains("1.1.1.1")) {
            addValidIp(ordered, "1.1.1.1");
        }
        for (int i = 1; i < fullChain.size(); i++) {
            addValidIp(ordered, fullChain.get(i));
        }
        return ordered;
    }

    public static TlsHttpClient.HostResolver buildSystemCellularFallbackResolver(int dnsTimeoutMs) {
        RouteSnapshot active = resolveActiveRoute();
        if (!active.cellularAllowed || active.isHomeWifi) {
            return null;
        }
        String procText = readTextFileSafe(new File("/proc/net/route"));
        String cellDnsTxt = readTextFileSafe(new File(CELL_DNS_TXT_PATH));
        String cellIface = (active.iface != null && !active.iface.isEmpty()) ? active.iface : "rmnet0";
        List<String> servers = selectFastCellularProbeServers(
                collectCellularDnsServers(cellIface, cellDnsTxt, procText, true));
        if (servers.isEmpty()) {
            return null;
        }
        return new HomeWifiDnsResolver(null, servers, Math.min(Math.max(400, dnsTimeoutMs), 1000), 2);
    }

    public static List<String> collectCellularDnsServers(
            String cellIface,
            String cellDnsTxt,
            String procNetRouteText,
            boolean includeSystemProps) {
        List<String> out = new ArrayList<String>(6);
        if (cellDnsTxt != null && !cellDnsTxt.isEmpty()) {
            String[] lines = cellDnsTxt.split("\n");
            for (int i = 0; i < lines.length; i++) {
                addValidIp(out, lines[i]);
            }
        }
        if (includeSystemProps) {
            if (cellIface != null && !cellIface.isEmpty() && !isWifiIfaceName(cellIface)) {
                addValidIp(out, readSystemProp("dhcp." + cellIface + ".dns1"));
                addValidIp(out, readSystemProp("dhcp." + cellIface + ".dns2"));
                addValidIp(out, readSystemProp("net." + cellIface + ".dns1"));
                addValidIp(out, readSystemProp("net." + cellIface + ".dns2"));
            }
            addValidIp(out, readSystemProp("dhcp.rmnet0.dns1"));
            addValidIp(out, readSystemProp("dhcp.rmnet0.dns2"));
            addValidIp(out, readSystemProp("net.rmnet0.dns1"));
            addValidIp(out, readSystemProp("net.rmnet0.dns2"));
        }
        List<String> procRoutes = extractCellularDnsFromProcRoute(procNetRouteText, cellIface);
        for (int i = 0; i < procRoutes.size(); i++) {
            addValidIp(out, procRoutes.get(i));
        }
        if (includeSystemProps) {
            addValidIp(out, readSystemProp("net.dns1"));
            addValidIp(out, readSystemProp("net.dns2"));
        }
        addValidIp(out, "1.1.1.1");
        addValidIp(out, "8.8.8.8");
        return out;
    }

    public static List<String> extractCellularDnsFromProcRoute(String procNetRouteText, String cellIface) {
        List<String> priv = new ArrayList<String>(4);
        List<String> pub = new ArrayList<String>(4);
        if (procNetRouteText == null || procNetRouteText.isEmpty()) {
            return priv;
        }
        String wantIface = (cellIface != null && !cellIface.trim().isEmpty() && !isWifiIfaceName(cellIface))
                ? cellIface.trim() : null;
        String[] lines = procNetRouteText.split("\n");
        for (int i = 0; i < lines.length; i++) {
            String line = lines[i].trim();
            if (line.isEmpty() || line.startsWith("Iface")) continue;
            String[] cols = line.split("\\s+");
            if (cols.length < 8) continue;
            String iface = cols[0];
            if (isWifiIfaceName(iface) || "lo".equals(iface)) continue;
            if (wantIface != null && !wantIface.equals(iface) && !iface.startsWith("rmnet")) continue;
            String destHex = cols[1];
            String gwHex = cols[2];
            String flagsHex = cols[3];
            String maskHex = cols[7];
            if ("00000000".equals(destHex) || "00000000".equals(gwHex) || !"FFFFFFFF".equalsIgnoreCase(maskHex)) {
                continue;
            }
            int flags;
            try {
                flags = Integer.parseInt(flagsHex, 16);
            } catch (NumberFormatException e) {
                continue;
            }
            if ((flags & 0x3) != 0x3) continue;
            String ip = decodeLittleEndianHexIpv4(destHex);
            if (ip == null || !HomeWifiDnsResolver.isIpv4Literal(ip)) continue;
            if (isPrivateOrCgnatIpv4(ip)) {
                addValidIp(priv, ip);
            } else {
                addValidIp(pub, ip);
            }
        }
        for (int i = 0; i < pub.size(); i++) {
            addValidIp(priv, pub.get(i));
        }
        return priv;
    }

    static String decodeLittleEndianHexIpv4(String hex) {
        if (hex == null || hex.length() != 8) return null;
        try {
            int b4 = Integer.parseInt(hex.substring(0, 2), 16);
            int b3 = Integer.parseInt(hex.substring(2, 4), 16);
            int b2 = Integer.parseInt(hex.substring(4, 6), 16);
            int b1 = Integer.parseInt(hex.substring(6, 8), 16);
            return b1 + "." + b2 + "." + b3 + "." + b4;
        } catch (NumberFormatException e) {
            return null;
        }
    }

    static boolean isPrivateOrCgnatIpv4(String ip) {
        if (!HomeWifiDnsResolver.isIpv4Literal(ip)) return false;
        String[] parts = ip.split("\\.");
        int o1 = Integer.parseInt(parts[0]);
        int o2 = Integer.parseInt(parts[1]);
        if (o1 == 10) return true;
        if (o1 == 172 && o2 >= 16 && o2 <= 31) return true;
        if (o1 == 192 && o2 == 168) return true;
        return o1 == 100 && o2 >= 64 && o2 <= 127;
    }

    public static String readInterfaceIpv4(String ifaceName) {
        try {
            NetworkInterface nif = NetworkInterface.getByName(ifaceName);
            if (nif == null || !nif.isUp()) return "";
            Enumeration<InetAddress> addrs = nif.getInetAddresses();
            while (addrs.hasMoreElements()) {
                InetAddress a = addrs.nextElement();
                if (a instanceof Inet4Address && !a.isLoopbackAddress()) {
                    String ip = a.getHostAddress();
                    if (ip != null && !ip.startsWith("127.")) {
                        return ip;
                    }
                }
            }
        } catch (Throwable ignored) {}
        return "";
    }

    private static boolean isWifiIfaceName(String iface) {
        if (iface == null) return false;
        String lower = iface.toLowerCase(Locale.US);
        return lower.startsWith("wlan") || lower.startsWith("wifi") || lower.startsWith("ap");
    }

    private static String formatHomeWifiLabel(int rssi, int freqMhz) {
        StringBuilder sb = new StringBuilder(36);
        sb.append("Home Wi-Fi");
        if (rssi < 0 || freqMhz > 0) {
            sb.append(" (");
            if (rssi < 0) {
                sb.append(rssi).append(" dBm");
            }
            if (freqMhz > 0) {
                if (rssi < 0) sb.append(" \u00B7 ");
                sb.append(freqMhz >= 4900 ? "5 GHz" : "2.4 GHz");
            }
            sb.append(')');
        } else {
            sb.append(" (wlan0)");
        }
        return sb.toString();
    }

    private static void addValidIp(List<String> out, String candidate) {
        if (candidate == null) return;
        String clean = candidate.trim();
        if (clean.isEmpty() || "0.0.0.0".equals(clean)) return;
        if (HomeWifiDnsResolver.isIpv4Literal(clean) && !out.contains(clean)) {
            out.add(clean);
        }
    }

    static String readSystemProp(String key) {
        try {
            Class<?> sp = Class.forName("android.os.SystemProperties");
            Method get = sp.getMethod("get", String.class, String.class);
            Object val = get.invoke(null, key, "");
            return val instanceof String ? ((String) val).trim() : "";
        } catch (Throwable ignored) {
            return "";
        }
    }

    private static String readTextFileSafe(File f) {
        if (f == null || !f.isFile()) return "";
        StringBuilder sb = new StringBuilder(512);
        try {
            BufferedReader br = new BufferedReader(
                    new InputStreamReader(new FileInputStream(f), "UTF-8"), 512);
            try {
                String line;
                while ((line = br.readLine()) != null) {
                    sb.append(line).append('\n');
                }
            } finally {
                br.close();
            }
        } catch (Exception e) {
            return "";
        }
        return sb.toString();
    }
}
