package frc.lib.fluxfig;

import java.util.List;
import java.util.Locale;

/**
 * Shared zero-dependency offline system telemetry snapshot ({@code system-snapshot.txt}) and
 * SystemCore / roboRIO watch facade used by {@code FluxTray}, {@code FluxProcessor}, and the FLUX
 * 10413 robot repositories.
 */
public record FluxSystemSnapshot(
    String controllerType,
    String hostname,
    String kernelVersion,
    double uptimeSec,
    double loopPeriodMs,
    double loopMedianMs,
    double loopP99Ms,
    double loopMaxMs,
    double firstEnablePeakMs,
    double odometryJitterMaxMs,
    double driveTraceMaxMs,
    double visionTraceMaxMs,
    double superstructureTraceMaxMs,
    double totalCpuPct,
    double javaProcessCpuPct,
    double visionDaemonCpuPct,
    double softIrqPct,
    double hardIrqPct,
    double ioWaitPct,
    long spiCanIrqCount,
    long usbXhciIrqCount,
    double cpuTempC,
    double cpuFreqMHz,
    int throttledFlags,
    double heapAllocRateMbPerSec,
    int gcCount,
    double gcTotalPauseMs,
    int gcCorrelatedLoopSpikes,
    double freeStorageMb,
    double logWriteLatencyMaxMs,
    double ipc,
    double l1dCacheMissPct,
    double llcMissPct,
    long involuntaryContextSwitches,
    List<CanInterfaceStats> canInterfaces,
    double phoenixSignalsTraceMaxMs,
    double commandSchedulerTraceMaxMs,
    double robotContainerTraceMaxMs,
    double internalFreeStorageMb,
    double usbFreeStorageMb,
    int traceOverrunSamples) {

  /** Backward-compatible 40-argument constructor for existing roboRIO/SystemCore callers. */
  public FluxSystemSnapshot(
      String controllerType,
      String hostname,
      String kernelVersion,
      double uptimeSec,
      double loopPeriodMs,
      double loopMedianMs,
      double loopP99Ms,
      double loopMaxMs,
      double firstEnablePeakMs,
      double odometryJitterMaxMs,
      double driveTraceMaxMs,
      double visionTraceMaxMs,
      double superstructureTraceMaxMs,
      double totalCpuPct,
      double javaProcessCpuPct,
      double visionDaemonCpuPct,
      double softIrqPct,
      double hardIrqPct,
      double ioWaitPct,
      long spiCanIrqCount,
      long usbXhciIrqCount,
      double cpuTempC,
      double cpuFreqMHz,
      int throttledFlags,
      double heapAllocRateMbPerSec,
      int gcCount,
      double gcTotalPauseMs,
      int gcCorrelatedLoopSpikes,
      double freeStorageMb,
      double logWriteLatencyMaxMs,
      double ipc,
      double l1dCacheMissPct,
      double llcMissPct,
      long involuntaryContextSwitches,
      List<CanInterfaceStats> canInterfaces,
      double phoenixSignalsTraceMaxMs,
      double commandSchedulerTraceMaxMs,
      double robotContainerTraceMaxMs,
      double internalFreeStorageMb,
      double usbFreeStorageMb) {
    this(
        controllerType,
        hostname,
        kernelVersion,
        uptimeSec,
        loopPeriodMs,
        loopMedianMs,
        loopP99Ms,
        loopMaxMs,
        firstEnablePeakMs,
        odometryJitterMaxMs,
        driveTraceMaxMs,
        visionTraceMaxMs,
        superstructureTraceMaxMs,
        totalCpuPct,
        javaProcessCpuPct,
        visionDaemonCpuPct,
        softIrqPct,
        hardIrqPct,
        ioWaitPct,
        spiCanIrqCount,
        usbXhciIrqCount,
        cpuTempC,
        cpuFreqMHz,
        throttledFlags,
        heapAllocRateMbPerSec,
        gcCount,
        gcTotalPauseMs,
        gcCorrelatedLoopSpikes,
        freeStorageMb,
        logWriteLatencyMaxMs,
        ipc,
        l1dCacheMissPct,
        llcMissPct,
        involuntaryContextSwitches,
        canInterfaces,
        phoenixSignalsTraceMaxMs,
        commandSchedulerTraceMaxMs,
        robotContainerTraceMaxMs,
        internalFreeStorageMb,
        usbFreeStorageMb,
        -1);
  }

  /** Backward-compatible 35-argument constructor for existing SystemCore/roboRIO callers. */
  public FluxSystemSnapshot(
      String controllerType,
      String hostname,
      String kernelVersion,
      double uptimeSec,
      double loopPeriodMs,
      double loopMedianMs,
      double loopP99Ms,
      double loopMaxMs,
      double firstEnablePeakMs,
      double odometryJitterMaxMs,
      double driveTraceMaxMs,
      double visionTraceMaxMs,
      double superstructureTraceMaxMs,
      double totalCpuPct,
      double javaProcessCpuPct,
      double visionDaemonCpuPct,
      double softIrqPct,
      double hardIrqPct,
      double ioWaitPct,
      long spiCanIrqCount,
      long usbXhciIrqCount,
      double cpuTempC,
      double cpuFreqMHz,
      int throttledFlags,
      double heapAllocRateMbPerSec,
      int gcCount,
      double gcTotalPauseMs,
      int gcCorrelatedLoopSpikes,
      double freeStorageMb,
      double logWriteLatencyMaxMs,
      double ipc,
      double l1dCacheMissPct,
      double llcMissPct,
      long involuntaryContextSwitches,
      List<CanInterfaceStats> canInterfaces) {
    this(
        controllerType,
        hostname,
        kernelVersion,
        uptimeSec,
        loopPeriodMs,
        loopMedianMs,
        loopP99Ms,
        loopMaxMs,
        firstEnablePeakMs,
        odometryJitterMaxMs,
        driveTraceMaxMs,
        visionTraceMaxMs,
        superstructureTraceMaxMs,
        totalCpuPct,
        javaProcessCpuPct,
        visionDaemonCpuPct,
        softIrqPct,
        hardIrqPct,
        ioWaitPct,
        spiCanIrqCount,
        usbXhciIrqCount,
        cpuTempC,
        cpuFreqMHz,
        throttledFlags,
        heapAllocRateMbPerSec,
        gcCount,
        gcTotalPauseMs,
        gcCorrelatedLoopSpikes,
        freeStorageMb,
        logWriteLatencyMaxMs,
        ipc,
        l1dCacheMissPct,
        llcMissPct,
        involuntaryContextSwitches,
        canInterfaces,
        Double.NaN,
        Double.NaN,
        Double.NaN,
        Double.NaN,
        Double.NaN,
        -1);
  }

  /** Per-interface Linux SocketCAN or roboRIO CAN bus counters. */
  public record CanInterfaceStats(
      String iface,
      long rxPackets,
      long txPackets,
      long rxDropped,
      long txDropped,
      long rxOverErrors,
      int busErrorCount,
      int busRestarts,
      String canState) {}

  /** A single evaluated watch metric and its actionable engineering/pit decision. */
  public record WatchDecision(
      String category,
      String metricName,
      String measuredValue,
      String threshold,
      String severity,
      String anomalySummary,
      String actionableDecision) {}

  /**
   * Single non-intrusive BusyBox-safe shell command executed over SSH after a run to capture Linux
   * {@code /proc} and {@code /sys} counters on SystemCore or roboRIO 2.0 without touching robot
   * Java code. Verifies {@code /U} is a mounted filesystem in {@code /proc/mounts} before reporting
   * USB free space so an unmounted {@code /U} directory on internal flash never masks USB absence.
   */
  public static final String REMOTE_CAPTURE_SH_COMMAND =
      "echo '[PLATFORM]'; if [ -d /home/systemcore ] || ip link show can_s0 >/dev/null 2>&1; then"
          + " echo 'controllerType=SYSTEMCORE'; elif [ -d /home/lvuser ] || [ -f"
          + " /etc/natinst/share/ni-rt.ini ]; then echo 'controllerType=ROBORIO'; else echo"
          + " 'controllerType=UNKNOWN'; fi; echo \"hostname=$(hostname 2>/dev/null || echo 'NOT"
          + " MEASURED')\"; echo \"kernelVersion=$(uname -r 2>/dev/null || echo 'NOT MEASURED')\";"
          + " awk '{print \"uptimeSec=\"$1}' /proc/uptime 2>/dev/null || true; echo"
          + " '[CPU_AND_IRQ]'; s1=$(awk '/^cpu / {print $2,$3,$4,$5,$6,$7,$8; exit}' /proc/stat"
          + " 2>/dev/null || true); if [ -n \"$s1\" ]; then   sleep 0.2 2>/dev/null || sleep 1;  "
          + " s2=$(awk '/^cpu / {print $2,$3,$4,$5,$6,$7,$8; exit}' /proc/stat 2>/dev/null ||"
          + " true);   printf '%s\\n%s\\n' \"$s1\" \"$s2\" | awk"
          + " 'NR==1{u1=$1;n1=$2;s1=$3;i1=$4;w1=$5;h1=$6;q1=$7}"
          + " NR==2{du=$1-u1;dn=$2-n1;ds=$3-s1;di=$4-i1;dw=$5-w1;dh=$6-h1;dq=$7-q1;"
          + " dt=du+dn+ds+di+dw+dh+dq; if(dt>0){printf"
          + " \"totalCpuPct=%.1f\\nioWaitPct=%.1f\\nhardIrqPct=%.1f\\nsoftIrqPct=%.1f\\n\","
          + " (dt-di)*100.0/dt, dw*100.0/dt, dh*100.0/dt, dq*100.0/dt}"
          + " else{t2=$1+$2+$3+$4+$5+$6+$7; if(t2>0){printf"
          + " \"totalCpuPct=%.1f\\nioWaitPct=%.1f\\nhardIrqPct=%.1f\\nsoftIrqPct=%.1f\\n\","
          + " (t2-$4)*100.0/t2, $5*100.0/t2, $6*100.0/t2, $7*100.0/t2}}}'; fi; if ps -eo pcpu,comm"
          + " >/dev/null 2>&1; then   ps -eo pcpu,comm 2>/dev/null | awk '$1 ~"
          + " /^[0-9]+(\\.[0-9]+)?$/ {if ($2 ~ /java/) j+=$1; if ($2 ~ /limelight|photon/) v+=$1}"
          + " END {if (j>0) printf \"javaProcessCpuPct=%.1f\\n\", j; if (v>0) printf"
          + " \"visionDaemonCpuPct=%.1f\\n\", v}'; elif top -b -n 1 >/dev/null 2>&1; then   top -b"
          + " -n 1 2>/dev/null | awk 'BEGIN{c=0} /PID/ && /CPU/"
          + " {for(i=1;i<=NF;i++){if($i==\"%CPU\"){c=i;break} else if($i ~ /CPU/) c=i} next} c>0 &&"
          + " NF>=c {v=$c; gsub(/%/,\"\",v); if(v ~ /^[0-9]+(\\.[0-9]+)?$/){if($0 ~ /java/) j+=v;"
          + " if($0 ~ /limelight|photon/) vis+=v}} END {if(j>0) printf"
          + " \"javaProcessCpuPct=%.1f\\n\", j; if(vis>0) printf \"visionDaemonCpuPct=%.1f\\n\","
          + " vis}'; fi; echo '[THERMAL_AND_POWER]'; if [ -f /sys/class/thermal/thermal_zone0/temp"
          + " ]; then awk '{printf \"cpuTempC=%.1f\\n\", $1/1000.0}'"
          + " /sys/class/thermal/thermal_zone0/temp; fi; if [ -f"
          + " /sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq ]; then awk '{printf"
          + " \"cpuFreqMHz=%.0f\\n\", $1/1000.0}'"
          + " /sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq; fi; if command -v vcgencmd"
          + " >/dev/null 2>&1; then vcgencmd get_throttled 2>/dev/null | sed"
          + " 's/throttled=/throttledHex=/' || true; fi; echo '[SOCKETCAN]'; for d in"
          + " /sys/class/net/can*; do   [ -e \"$d\" ] || continue;   b=$(basename \"$d\");  "
          + " rxp=$(cat \"$d/statistics/rx_packets\" 2>/dev/null || echo 0);   txp=$(cat"
          + " \"$d/statistics/tx_packets\" 2>/dev/null || echo 0);   rxd=$(cat"
          + " \"$d/statistics/rx_dropped\" 2>/dev/null || echo 0);   txd=$(cat"
          + " \"$d/statistics/tx_dropped\" 2>/dev/null || echo 0);   rxo=$(cat"
          + " \"$d/statistics/rx_over_errors\" 2>/dev/null || echo 0);   ipout=$(ip -d -s link show"
          + " \"$b\" 2>/dev/null || true);   st=$(printf '%s\\n' \"$ipout\" | awk '/can state/"
          + " {for(i=1;i<=NF;i++) if($i==\"state\") {print $(i+1); exit}}');   berr=$(printf"
          + " '%s\\n' \"$ipout\" | awk '/berr-counter/ {tx=0; rx=0; for(i=1;i<=NF;i++)"
          + " {if($i==\"tx\") tx=$(i+1)+0; if($i==\"rx\") rx=$(i+1)+0} print tx+rx; exit}');   if ["
          + " -z \"$berr\" ]; then berr=$(printf '%s\\n' \"$ipout\" | awk '/bus-errors/ {col=0;"
          + " for(i=1;i<=NF;i++) if($i==\"bus-errors\") {col=i; break} if(col>0 && getline>0) print"
          + " $(col)+0; exit}'); fi;   rst=$(printf '%s\\n' \"$ipout\" | awk '/re-started|restarts/"
          + " {col=1; for(i=1;i<=NF;i++) if($i ~ /^re-?start/) {col=i; break} if(getline>0) print"
          + " $(col)+0; exit}');   echo"
          + " \"can.${b}=${rxp},${txp},${rxd},${txd},${rxo},${berr:-0},${rst:-0},${st:-UNKNOWN}\";"
          + " done; echo '[STORAGE]'; int_mb=\"\"; usb_mb=\"\"; for d in /home/lvuser"
          + " /home/systemcore /; do   if [ -d \"$d\" ]; then     int_mb=$(df -k \"$d\" 2>/dev/null"
          + " | awk 'NR>1 && NF>=4 {avail=$(NF-2)} END {if (avail ~ /^[0-9]+$/) printf \"%.1f\","
          + " avail/1024.0}');     [ -n \"$int_mb\" ] && break;   fi; done; if grep -q ' /U '"
          + " /proc/mounts 2>/dev/null; then   for d in /U/logs /U; do     if [ -d \"$d\" ]; then  "
          + "     usb_mb=$(df -k \"$d\" 2>/dev/null | awk 'NR>1 && NF>=4 {avail=$(NF-2)} END {if"
          + " (avail ~ /^[0-9]+$/) printf \"%.1f\", avail/1024.0}');       [ -n \"$usb_mb\" ] &&"
          + " break;     fi;   done; fi; [ -n \"$int_mb\" ] && echo"
          + " \"internalFreeStorageMb=$int_mb\"; [ -n \"$usb_mb\" ] && echo"
          + " \"usbFreeStorageMb=$usb_mb\"; if [ -n \"$int_mb\" ] && [ -n \"$usb_mb\" ]; then   awk"
          + " -v a=\"$int_mb\" -v b=\"$usb_mb\" 'BEGIN {printf \"freeStorageMb=%.1f\\n\", (a < b ?"
          + " a : b)}'; elif [ -n \"$int_mb\" ]; then   echo \"freeStorageMb=$int_mb\"; elif [ -n"
          + " \"$usb_mb\" ]; then   echo \"freeStorageMb=$usb_mb\"; fi";

  /** Creates a nominal healthy SystemCore baseline snapshot. */
  public static FluxSystemSnapshot healthySystemCoreBaseline() {
    List<CanInterfaceStats> cans =
        List.of(
            new CanInterfaceStats("can_s0", 385_000L, 92_000L, 0L, 0L, 0L, 0, 0, "ERROR-ACTIVE"),
            new CanInterfaceStats("can_s1", 0L, 0L, 0L, 0L, 0L, 0, 0, "ERROR-ACTIVE"),
            new CanInterfaceStats("can_s2", 142_000L, 48_000L, 0L, 0L, 0L, 0, 0, "ERROR-ACTIVE"),
            new CanInterfaceStats("can_s3", 0L, 0L, 0L, 0L, 0L, 0, 0, "ERROR-ACTIVE"),
            new CanInterfaceStats("can_s4", 18_500L, 4_200L, 0L, 0L, 0L, 0, 0, "ERROR-ACTIVE"));
    return new FluxSystemSnapshot(
        "SYSTEMCORE",
        "SystemCore-10413",
        "6.6.47-rt39-v8-16k+",
        482.5,
        5.0,
        1.48,
        2.85,
        4.10,
        3.95,
        0.38,
        0.52,
        0.61,
        0.24,
        42.0,
        11.5,
        26.0,
        4.5,
        1.2,
        0.4,
        41_200L,
        28_400L,
        58.4,
        2400.0,
        0x0,
        0.18,
        2,
        0.9,
        0,
        1180.0,
        2.1,
        1.42,
        1.8,
        3.2,
        18L,
        cans);
  }

  /** Returns true when this snapshot describes a roboRIO controller. */
  public boolean isRoboRio() {
    return controllerType != null && controllerType.toUpperCase(Locale.ROOT).contains("ROBORIO");
  }

  /** Returns true when this snapshot describes a SystemCore controller. */
  public boolean isSystemCore() {
    return controllerType != null && controllerType.toUpperCase(Locale.ROOT).contains("SYSTEMCORE");
  }

  /** Returns how many applicable watch metric categories have at least one measured value. */
  public int measuredMetricCount() {
    int count = 0;
    if (Double.isFinite(loopP99Ms) || Double.isFinite(loopMaxMs) || Double.isFinite(loopMedianMs)) {
      count++;
    }
    if (Double.isFinite(driveTraceMaxMs)
        || Double.isFinite(visionTraceMaxMs)
        || Double.isFinite(superstructureTraceMaxMs)
        || Double.isFinite(phoenixSignalsTraceMaxMs)
        || Double.isFinite(commandSchedulerTraceMaxMs)
        || Double.isFinite(robotContainerTraceMaxMs)) {
      count++;
    }
    if (Double.isFinite(firstEnablePeakMs)) {
      count++;
    }
    if (Double.isFinite(totalCpuPct) || Double.isFinite(javaProcessCpuPct)) {
      count++;
    }
    if (Double.isFinite(softIrqPct) || Double.isFinite(ioWaitPct)) {
      count++;
    }
    if (Double.isFinite(freeStorageMb)
        || Double.isFinite(internalFreeStorageMb)
        || Double.isFinite(usbFreeStorageMb)) {
      count++;
    }
    if (!canInterfaces.isEmpty()) {
      count++;
    }
    if (Double.isFinite(heapAllocRateMbPerSec) || gcCount >= 0 || gcCorrelatedLoopSpikes >= 0) {
      count++;
    }
    if (!isRoboRio()) {
      if (Double.isFinite(odometryJitterMaxMs)) {
        count++;
      }
      if (Double.isFinite(visionDaemonCpuPct)) {
        count++;
      }
      if (Double.isFinite(cpuTempC) || Double.isFinite(cpuFreqMHz)) {
        count++;
      }
      if (throttledFlags >= 0) {
        count++;
      }
      if (Double.isFinite(logWriteLatencyMaxMs)) {
        count++;
      }
      if (Double.isFinite(ipc)
          || Double.isFinite(l1dCacheMissPct)
          || Double.isFinite(llcMissPct)
          || involuntaryContextSwitches >= 0) {
        count++;
      }
    }
    return count;
  }

  /**
   * Returns total applicable watch metrics for this controller (8 on roboRIO, 14 on SystemCore).
   */
  public int applicableMetricCount() {
    return isRoboRio() ? 8 : 14;
  }

  /**
   * Computes an honest verdict summary ({@code CRITICAL}, {@code WARN}, {@code NO DATA}, or {@code
   * NOMINAL}).
   */
  public String verdictSummary(List<WatchDecision> decisions) {
    if (decisions != null && !decisions.isEmpty()) {
      for (WatchDecision d : decisions) {
        if ("CRITICAL".equalsIgnoreCase(d.severity())) {
          return "CRITICAL";
        }
      }
      return "WARN";
    }
    return measuredMetricCount() == 0 ? "NO DATA" : "NOMINAL";
  }

  /** Serializes this snapshot into canonical {@code system-snapshot.txt} format. */
  public String serialize() {
    return FluxSystemSnapshotParser.serialize(this);
  }

  /** Parses {@code system-snapshot.txt} text into a structured {@link FluxSystemSnapshot}. */
  public static FluxSystemSnapshot parse(String rawText) {
    return FluxSystemSnapshotParser.parse(rawText);
  }

  /** Formats a double metric or returns {@code "NOT MEASURED"} when {@code NaN}/infinite. */
  public static String formatMetric(double value, String formatPattern, String suffix) {
    if (!Double.isFinite(value)) {
      return "NOT MEASURED";
    }
    return String.format(Locale.US, formatPattern, value) + (suffix != null ? suffix : "");
  }

  /** Formats a non-negative integer counter or returns {@code "NOT MEASURED"} when absent. */
  public static String formatCounter(long value, String suffix) {
    if (value < 0) {
      return "NOT MEASURED";
    }
    return value + (suffix != null ? suffix : "");
  }

  /** Formats a non-negative hex bitmask or returns {@code "NOT MEASURED"} when absent. */
  public static String formatHexFlags(int value) {
    if (value < 0) {
      return "NOT MEASURED";
    }
    return String.format(Locale.US, "0x%x", value);
  }

  /** Evaluates all applicable offline watch metrics on this snapshot. */
  public List<WatchDecision> evaluate() {
    boolean hasStorage =
        Double.isFinite(freeStorageMb)
            || Double.isFinite(internalFreeStorageMb)
            || Double.isFinite(usbFreeStorageMb);
    return evaluate(this, true, hasStorage);
  }

  /** Evaluates all applicable offline watch metrics across 6 categories. */
  public static List<WatchDecision> evaluate(
      FluxSystemSnapshot s, boolean hasSnapshotFile, boolean evaluateStorage) {
    return FluxSystemSnapshotEvaluator.evaluate(s, hasSnapshotFile, evaluateStorage);
  }
}
