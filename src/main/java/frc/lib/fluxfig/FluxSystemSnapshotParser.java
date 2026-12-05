package frc.lib.fluxfig;

import frc.lib.fluxfig.FluxSystemSnapshot.CanInterfaceStats;
import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Package-private serializer and parser for {@code system-snapshot.txt} files backing {@link
 * FluxSystemSnapshot}.
 */
final class FluxSystemSnapshotParser {

  private FluxSystemSnapshotParser() {}

  static String serialize(FluxSystemSnapshot s) {
    StringBuilder sb = new StringBuilder(1024);
    sb.append("# FLUX 10413 Offline System & Controller Snapshot\n");
    sb.append("[PLATFORM]\n");
    appendStringLine(sb, "controllerType", s.controllerType());
    appendStringLine(sb, "hostname", s.hostname());
    appendStringLine(sb, "kernelVersion", s.kernelVersion());
    appendDoubleLine(sb, "uptimeSec", "%.1f", s.uptimeSec());

    sb.append("\n[LOOP_AND_TIMING]\n");
    appendDoubleLine(sb, "loopPeriodMs", "%.2f", s.loopPeriodMs());
    appendDoubleLine(sb, "loopMedianMs", "%.2f", s.loopMedianMs());
    appendDoubleLine(sb, "loopP99Ms", "%.2f", s.loopP99Ms());
    appendDoubleLine(sb, "loopMaxMs", "%.2f", s.loopMaxMs());
    appendDoubleLine(sb, "firstEnablePeakMs", "%.2f", s.firstEnablePeakMs());
    appendDoubleLine(sb, "odometryJitterMaxMs", "%.2f", s.odometryJitterMaxMs());
    appendDoubleLine(sb, "driveTraceMaxMs", "%.2f", s.driveTraceMaxMs());
    appendDoubleLine(sb, "visionTraceMaxMs", "%.2f", s.visionTraceMaxMs());
    appendDoubleLine(sb, "superstructureTraceMaxMs", "%.2f", s.superstructureTraceMaxMs());
    appendDoubleLine(sb, "phoenixSignalsTraceMaxMs", "%.2f", s.phoenixSignalsTraceMaxMs());
    appendDoubleLine(sb, "commandSchedulerTraceMaxMs", "%.2f", s.commandSchedulerTraceMaxMs());
    appendDoubleLine(sb, "robotContainerTraceMaxMs", "%.2f", s.robotContainerTraceMaxMs());
    appendLongLine(sb, "traceOverrunSamples", s.traceOverrunSamples());

    sb.append("\n[CPU_AND_IRQ]\n");
    appendDoubleLine(sb, "totalCpuPct", "%.1f", s.totalCpuPct());
    appendDoubleLine(sb, "javaProcessCpuPct", "%.1f", s.javaProcessCpuPct());
    appendDoubleLine(sb, "visionDaemonCpuPct", "%.1f", s.visionDaemonCpuPct());
    appendDoubleLine(sb, "softIrqPct", "%.1f", s.softIrqPct());
    appendDoubleLine(sb, "hardIrqPct", "%.1f", s.hardIrqPct());
    appendDoubleLine(sb, "ioWaitPct", "%.1f", s.ioWaitPct());
    appendLongLine(sb, "spiCanIrqCount", s.spiCanIrqCount());
    appendLongLine(sb, "usbXhciIrqCount", s.usbXhciIrqCount());

    sb.append("\n[THERMAL_AND_POWER]\n");
    appendDoubleLine(sb, "cpuTempC", "%.1f", s.cpuTempC());
    appendDoubleLine(sb, "cpuFreqMHz", "%.0f", s.cpuFreqMHz());
    if (s.throttledFlags() >= 0) {
      sb.append(String.format(Locale.US, "throttledHex=0x%x\n", s.throttledFlags()));
    }

    sb.append("\n[SOCKETCAN]\n");
    for (CanInterfaceStats c : s.canInterfaces()) {
      sb.append("can.")
          .append(c.iface())
          .append('=')
          .append(c.rxPackets())
          .append(',')
          .append(c.txPackets())
          .append(',')
          .append(c.rxDropped())
          .append(',')
          .append(c.txDropped())
          .append(',')
          .append(c.rxOverErrors())
          .append(',')
          .append(c.busErrorCount())
          .append(',')
          .append(c.busRestarts())
          .append(',')
          .append(c.canState())
          .append('\n');
    }

    sb.append("\n[JVM_AND_STORAGE]\n");
    appendDoubleLine(sb, "heapAllocRateMbPerSec", "%.2f", s.heapAllocRateMbPerSec());
    appendLongLine(sb, "gcCount", s.gcCount());
    appendDoubleLine(sb, "gcTotalPauseMs", "%.2f", s.gcTotalPauseMs());
    appendLongLine(sb, "gcCorrelatedLoopSpikes", s.gcCorrelatedLoopSpikes());
    appendDoubleLine(sb, "freeStorageMb", "%.1f", s.freeStorageMb());
    appendDoubleLine(sb, "internalFreeStorageMb", "%.1f", s.internalFreeStorageMb());
    appendDoubleLine(sb, "usbFreeStorageMb", "%.1f", s.usbFreeStorageMb());
    appendDoubleLine(sb, "logWriteLatencyMaxMs", "%.2f", s.logWriteLatencyMaxMs());

    sb.append("\n[HARDWARE_PMU]\n");
    appendDoubleLine(sb, "ipc", "%.2f", s.ipc());
    appendDoubleLine(sb, "l1dCacheMissPct", "%.2f", s.l1dCacheMissPct());
    appendDoubleLine(sb, "llcMissPct", "%.2f", s.llcMissPct());
    appendLongLine(sb, "involuntaryContextSwitches", s.involuntaryContextSwitches());
    return sb.toString();
  }

  static FluxSystemSnapshot parse(String rawText) {
    Map<String, String> kv = new LinkedHashMap<>();
    List<CanInterfaceStats> cans = new ArrayList<>();
    if (rawText != null) {
      for (String rawLine : rawText.split("\\R")) {
        String line = rawLine.trim();
        if (line.isEmpty() || line.startsWith("#") || line.startsWith("[")) {
          continue;
        }
        int eq = line.indexOf('=');
        if (eq <= 0) {
          continue;
        }
        String k = line.substring(0, eq).trim();
        String v = line.substring(eq + 1).trim();
        if (k.startsWith("can.")) {
          String iface = k.substring(4);
          String[] p = v.split(",", -1);
          if (p.length >= 8) {
            cans.add(
                new CanInterfaceStats(
                    iface,
                    parseLong(p[0], 0L),
                    parseLong(p[1], 0L),
                    parseLong(p[2], 0L),
                    parseLong(p[3], 0L),
                    parseLong(p[4], 0L),
                    (int) parseLong(p[5], 0L),
                    (int) parseLong(p[6], 0L),
                    p[7].trim()));
          }
        } else {
          kv.put(k, v);
        }
      }
    }

    String controllerType = nonBlankOrDefault(kv.get("controllerType"), "UNKNOWN");
    double internalFreeMb = parseDoubleOrNaN(kv.get("internalFreeStorageMb"));
    double usbFreeMb = parseDoubleOrNaN(kv.get("usbFreeStorageMb"));
    double parsedFreeMb = parseDoubleOrNaN(kv.get("freeStorageMb"));
    double effectiveFreeMb =
        Double.isFinite(parsedFreeMb)
            ? minFinite(parsedFreeMb, internalFreeMb, usbFreeMb)
            : minFinite(internalFreeMb, usbFreeMb, Double.NaN);

    return new FluxSystemSnapshot(
        controllerType,
        nonBlankOrDefault(kv.get("hostname"), "NOT MEASURED"),
        nonBlankOrDefault(kv.get("kernelVersion"), "NOT MEASURED"),
        parseDoubleOrNaN(kv.get("uptimeSec")),
        parseDoubleOrNaN(kv.get("loopPeriodMs")),
        parseDoubleOrNaN(kv.get("loopMedianMs")),
        parseDoubleOrNaN(kv.get("loopP99Ms")),
        parseDoubleOrNaN(kv.get("loopMaxMs")),
        parseDoubleOrNaN(kv.get("firstEnablePeakMs")),
        parseDoubleOrNaN(kv.get("odometryJitterMaxMs")),
        parseDoubleOrNaN(kv.get("driveTraceMaxMs")),
        parseDoubleOrNaN(kv.get("visionTraceMaxMs")),
        parseDoubleOrNaN(kv.get("superstructureTraceMaxMs")),
        parseDoubleOrNaN(kv.get("totalCpuPct")),
        parseDoubleOrNaN(kv.get("javaProcessCpuPct")),
        parseDoubleOrNaN(kv.get("visionDaemonCpuPct")),
        parseDoubleOrNaN(kv.get("softIrqPct")),
        parseDoubleOrNaN(kv.get("hardIrqPct")),
        parseDoubleOrNaN(kv.getOrDefault("ioWaitPct", kv.get("iowaitPct"))),
        parseLong(kv.get("spiCanIrqCount"), -1L),
        parseLong(kv.get("usbXhciIrqCount"), -1L),
        parseDoubleOrNaN(kv.get("cpuTempC")),
        parseDoubleOrNaN(kv.get("cpuFreqMHz")),
        parseHexOrInt(kv.get("throttledHex"), -1),
        parseDoubleOrNaN(kv.get("heapAllocRateMbPerSec")),
        (int) parseLong(kv.get("gcCount"), -1L),
        parseDoubleOrNaN(kv.get("gcTotalPauseMs")),
        (int) parseLong(kv.get("gcCorrelatedLoopSpikes"), -1L),
        effectiveFreeMb,
        parseDoubleOrNaN(kv.get("logWriteLatencyMaxMs")),
        parseDoubleOrNaN(kv.get("ipc")),
        parseDoubleOrNaN(kv.get("l1dCacheMissPct")),
        parseDoubleOrNaN(kv.get("llcMissPct")),
        parseLong(kv.get("involuntaryContextSwitches"), -1L),
        Collections.unmodifiableList(cans),
        parseDoubleOrNaN(kv.get("phoenixSignalsTraceMaxMs")),
        parseDoubleOrNaN(kv.get("commandSchedulerTraceMaxMs")),
        parseDoubleOrNaN(kv.get("robotContainerTraceMaxMs")),
        internalFreeMb,
        usbFreeMb,
        (int) parseLong(kv.get("traceOverrunSamples"), -1L));
  }

  static double minFinite(double a, double b, double c) {
    double best = Double.NaN;
    if (Double.isFinite(a)) {
      best = a;
    }
    if (Double.isFinite(b)) {
      best = Double.isFinite(best) ? Math.min(best, b) : b;
    }
    if (Double.isFinite(c)) {
      best = Double.isFinite(best) ? Math.min(best, c) : c;
    }
    return best;
  }

  private static void appendStringLine(StringBuilder sb, String key, String value) {
    if (value != null && !value.isBlank() && !"NOT MEASURED".equalsIgnoreCase(value.trim())) {
      sb.append(key).append('=').append(value).append('\n');
    }
  }

  private static void appendDoubleLine(
      StringBuilder sb, String key, String formatPattern, double value) {
    if (Double.isFinite(value)) {
      sb.append(key)
          .append('=')
          .append(String.format(Locale.US, formatPattern, value))
          .append('\n');
    }
  }

  private static void appendLongLine(StringBuilder sb, String key, long value) {
    if (value >= 0L) {
      sb.append(key).append('=').append(value).append('\n');
    }
  }

  private static String nonBlankOrDefault(String s, String def) {
    if (s == null || s.isBlank()) {
      return def;
    }
    return s.trim();
  }

  private static double parseDoubleOrNaN(String s) {
    if (s == null || s.isBlank()) {
      return Double.NaN;
    }
    String clean = s.trim();
    if ("NOT MEASURED".equalsIgnoreCase(clean) || "NaN".equalsIgnoreCase(clean)) {
      return Double.NaN;
    }
    try {
      double parsed = Double.parseDouble(clean);
      return Double.isFinite(parsed) ? parsed : Double.NaN;
    } catch (NumberFormatException e) {
      return Double.NaN;
    }
  }

  private static long parseLong(String s, long def) {
    if (s == null || s.isBlank()) {
      return def;
    }
    String clean = s.trim();
    if ("NOT MEASURED".equalsIgnoreCase(clean)) {
      return def;
    }
    try {
      return Long.parseLong(clean);
    } catch (NumberFormatException e) {
      return def;
    }
  }

  private static int parseHexOrInt(String s, int def) {
    if (s == null || s.isBlank()) {
      return def;
    }
    String clean = s.trim().toLowerCase(Locale.ROOT);
    if ("not measured".equals(clean)) {
      return def;
    }
    try {
      if (clean.startsWith("0x")) {
        return Integer.parseUnsignedInt(clean.substring(2), 16);
      }
      return Integer.parseInt(clean);
    } catch (NumberFormatException e) {
      return def;
    }
  }
}
