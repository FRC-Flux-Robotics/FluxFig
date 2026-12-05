package frc.lib.fluxfig;

import frc.lib.fluxfig.FluxSystemSnapshot.CanInterfaceStats;
import frc.lib.fluxfig.FluxSystemSnapshot.WatchDecision;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Package-private watch evaluator for {@link FluxSystemSnapshot} mapping system health metrics to
 * actionable engineering and pit decisions.
 */
final class FluxSystemSnapshotEvaluator {

  private static final int SUSTAINED_TRACE_OVERRUN_MIN_SAMPLES = 3;

  private FluxSystemSnapshotEvaluator() {}

  static List<WatchDecision> evaluate(
      FluxSystemSnapshot s, boolean hasSnapshotFile, boolean evaluateStorage) {
    List<WatchDecision> out = new ArrayList<>();
    boolean isSystemCore = s.isSystemCore();
    boolean isRoboRio = s.isRoboRio();
    boolean hasMeasuredLoopPeriod = Double.isFinite(s.loopPeriodMs()) && s.loopPeriodMs() > 0.0;
    double effectivePeriodMs =
        hasMeasuredLoopPeriod ? s.loopPeriodMs() : (isSystemCore ? 5.0 : 20.0);
    boolean isSlowLoop = !isSystemCore || effectivePeriodMs >= 15.0;

    evaluateLoopTiming(s, isSystemCore, isSlowLoop, hasMeasuredLoopPeriod, effectivePeriodMs, out);
    evaluateSubsystemTraces(s, effectivePeriodMs, out);
    evaluateColdJitAndOdometry(s, isSystemCore, isRoboRio, effectivePeriodMs, out);
    evaluateSocketCanAndSoftIrq(s, out);
    evaluateCpuThermalAndPower(s, hasSnapshotFile, out);
    evaluateJvmAndGc(s, isSystemCore, isRoboRio, out);
    evaluateStorageAndPmu(s, hasSnapshotFile, evaluateStorage, out);

    return Collections.unmodifiableList(out);
  }

  private static void evaluateLoopTiming(
      FluxSystemSnapshot s,
      boolean isSystemCore,
      boolean isSlowLoop,
      boolean hasMeasuredLoopPeriod,
      double effectivePeriodMs,
      List<WatchDecision> out) {
    double p99LimitMs = isSlowLoop ? effectivePeriodMs : effectivePeriodMs * 1.30;
    double p99CriticalMs = isSlowLoop ? effectivePeriodMs * 1.50 : effectivePeriodMs * 1.75;
    double maxOverrunLimitMs = effectivePeriodMs * 1.25;
    double maxCriticalMs = effectivePeriodMs * 2.0;

    String loopDecision =
        (isSystemCore && !isSlowLoop)
            ? "Decision: Change loopPeriodMs in parameters.csv (FluxFig) from 5 ms (200 Hz) to 10"
                + " ms (100 Hz) so ChassisSpeeds.discretize() and PID dt stay deterministic."
            : "Decision: Profile PhoenixSignals/CommandScheduler/RobotContainer traces in"
                + " AdvantageScope and move blocking CAN/vision work off the 50 Hz main thread.";

    String periodNote =
        hasMeasuredLoopPeriod
            ? String.format(
                Locale.US,
                "%.0f Hz budget (%.1f ms period)",
                1000.0 / effectivePeriodMs,
                effectivePeriodMs)
            : String.format(
                Locale.US,
                "conservative %.1f ms fallback (loopPeriodMs=NOT MEASURED)",
                effectivePeriodMs);

    if (Double.isFinite(s.loopP99Ms()) && s.loopP99Ms() > p99LimitMs) {
      out.add(
          new WatchDecision(
              "1. Loop & Thread Timing",
              "Loop Period Jitter (p99 Δt)",
              String.format(
                  Locale.US,
                  "p99=%s (max=%s)",
                  FluxSystemSnapshot.formatMetric(s.loopP99Ms(), "%.2f", " ms"),
                  FluxSystemSnapshot.formatMetric(s.loopMaxMs(), "%.2f", " ms")),
              String.format(Locale.US, "<= %.2f ms", p99LimitMs),
              s.loopP99Ms() > p99CriticalMs ? "CRITICAL" : "WARN",
              String.format(
                  Locale.US, "Control loop p99 (%.2f ms) exceeded %s.", s.loopP99Ms(), periodNote),
              loopDecision));
    } else if (Double.isFinite(s.loopMaxMs()) && s.loopMaxMs() > maxOverrunLimitMs) {
      out.add(
          new WatchDecision(
              "1. Loop & Thread Timing",
              "Control Loop Overrun (Max Loop Time)",
              String.format(
                  Locale.US,
                  "max=%s (p50=%s, p99=%s)",
                  FluxSystemSnapshot.formatMetric(s.loopMaxMs(), "%.2f", " ms"),
                  FluxSystemSnapshot.formatMetric(s.loopMedianMs(), "%.2f", " ms"),
                  FluxSystemSnapshot.formatMetric(s.loopP99Ms(), "%.2f", " ms")),
              String.format(Locale.US, "<= %.2f ms", maxOverrunLimitMs),
              s.loopMaxMs() > maxCriticalMs ? "CRITICAL" : "WARN",
              String.format(
                  Locale.US,
                  "Peak control loop execution (%.2f ms) overran %s.",
                  s.loopMaxMs(),
                  periodNote),
              loopDecision));
    }
  }

  private static void evaluateSubsystemTraces(
      FluxSystemSnapshot s, double effectivePeriodMs, List<WatchDecision> out) {
    double traceScale = Math.max(1.0, effectivePeriodMs / 5.0);
    double driveLimitMs = 2.0 * traceScale;
    double visionLimitMs = 2.5 * traceScale;
    double superLimitMs = 1.5 * traceScale;
    double phoenixLimitMs = 1.5 * traceScale;
    double schedulerLimitMs = 2.5 * traceScale;
    double containerLimitMs = 1.5 * traceScale;
    double traceCriticalMs = 4.0 * traceScale;

    double[] vals = {
      s.visionTraceMaxMs(),
      s.driveTraceMaxMs(),
      s.superstructureTraceMaxMs(),
      s.phoenixSignalsTraceMaxMs(),
      s.commandSchedulerTraceMaxMs(),
      s.robotContainerTraceMaxMs()
    };
    double[] limits = {
      visionLimitMs, driveLimitMs, superLimitMs, phoenixLimitMs, schedulerLimitMs, containerLimitMs
    };
    String[] names = {
      "VisionMs",
      "DriveMs",
      "SuperstructureMs",
      "PhoenixSignalsMs",
      "CommandSchedulerMs",
      "RobotContainerMs"
    };

    String culprit = null;
    double peak = -1.0;
    for (int i = 0; i < vals.length; i++) {
      if (Double.isFinite(vals[i]) && vals[i] > limits[i] && vals[i] > peak) {
        peak = vals[i];
        culprit = names[i];
      }
    }
    if (culprit == null) {
      return;
    }

    boolean hasRoboRioTraces =
        Double.isFinite(s.phoenixSignalsTraceMaxMs())
            || Double.isFinite(s.commandSchedulerTraceMaxMs())
            || Double.isFinite(s.robotContainerTraceMaxMs());
    String measuredSummary =
        hasRoboRioTraces
            ? String.format(
                Locale.US,
                "PhoenixSignals=%s, CommandScheduler=%s, RobotContainer=%s",
                FluxSystemSnapshot.formatMetric(s.phoenixSignalsTraceMaxMs(), "%.2f", " ms"),
                FluxSystemSnapshot.formatMetric(s.commandSchedulerTraceMaxMs(), "%.2f", " ms"),
                FluxSystemSnapshot.formatMetric(s.robotContainerTraceMaxMs(), "%.2f", " ms"))
            : String.format(
                Locale.US,
                "Drive=%s, Vision=%s, Super=%s",
                FluxSystemSnapshot.formatMetric(s.driveTraceMaxMs(), "%.2f", " ms"),
                FluxSystemSnapshot.formatMetric(s.visionTraceMaxMs(), "%.2f", " ms"),
                FluxSystemSnapshot.formatMetric(s.superstructureTraceMaxMs(), "%.2f", " ms"));
    String thresholdSummary =
        hasRoboRioTraces
            ? String.format(
                Locale.US,
                "PhoenixSignals <= %.1f ms, CommandScheduler <= %.1f ms, RobotContainer <= %.1f ms",
                phoenixLimitMs,
                schedulerLimitMs,
                containerLimitMs)
            : String.format(
                Locale.US,
                "Drive <= %.1f ms, Vision <= %.1f ms, Super <= %.1f ms",
                driveLimitMs,
                visionLimitMs,
                superLimitMs);

    String traceDecision;
    if ("VisionMs".equals(culprit)) {
      traceDecision =
          "Decision: Cap per-loop camera queue drain or tighten AprilTag max-distance/ambiguity"
              + " rejection in Vision.periodic().";
    } else if ("PhoenixSignalsMs".equals(culprit)) {
      traceDecision =
          "Decision: Check CANivore bus utilization (< 60%) and verify swerve/gyro StatusSignals"
              + " are not double-refreshed in PhoenixSignals.refreshAll().";
    } else if ("CommandSchedulerMs".equals(culprit)) {
      traceDecision =
          "Decision: Profile subsystem periodic() and active command execute() methods in"
              + " AdvantageScope to remove blocking CAN or allocation spikes.";
    } else if ("RobotContainerMs".equals(culprit)) {
      traceDecision =
          "Decision: Profile RobotContainer.periodicUpdate() (BatteryIO, FaultSupervisor, dashboard"
              + " updates) for blocking I/O or slow loops.";
    } else {
      traceDecision =
          "Decision: Move synchronous CTRE configurator .apply() calls out of periodic() into init"
              + " or async background worker.";
    }

    boolean sustainedPostWarmup =
        s.traceOverrunSamples() >= 0
            ? s.traceOverrunSamples() >= SUSTAINED_TRACE_OVERRUN_MIN_SAMPLES
            : (Double.isFinite(s.loopP99Ms()) && s.loopP99Ms() > traceCriticalMs);
    String severity = (peak > traceCriticalMs && sustainedPostWarmup) ? "CRITICAL" : "WARN";
    String anomalySummary =
        (peak > traceCriticalMs && !sustainedPostWarmup)
            ? String.format(
                Locale.US,
                "%s had a transient spike to %.2f ms in LoggedTracer (single/warm-up spike without"
                    + " sustained post-warmup overrun; reported as WARN).",
                culprit,
                peak)
            : String.format(Locale.US, "%s spiked to %.2f ms in LoggedTracer.", culprit, peak);

    out.add(
        new WatchDecision(
            "1. Loop & Thread Timing",
            "Per-Subsystem Execution Breakdown (" + culprit + ")",
            measuredSummary,
            thresholdSummary,
            severity,
            anomalySummary,
            traceDecision));
  }

  private static void evaluateColdJitAndOdometry(
      FluxSystemSnapshot s,
      boolean isSystemCore,
      boolean isRoboRio,
      double effectivePeriodMs,
      List<WatchDecision> out) {
    double firstEnableLimitMs = Math.max(12.0, effectivePeriodMs * 2.4);
    if (Double.isFinite(s.firstEnablePeakMs())
        && Double.isFinite(s.loopMedianMs())
        && s.firstEnablePeakMs() > firstEnableLimitMs
        && s.loopMedianMs() > 0.0
        && s.loopMedianMs() < effectivePeriodMs * 0.7) {
      out.add(
          new WatchDecision(
              "1. Loop & Thread Timing",
              "First-Enable Cold JIT Spike (t=0..0.5s)",
              String.format(
                  Locale.US,
                  "FirstEnable=%.2f ms vs Median=%.2f ms",
                  s.firstEnablePeakMs(),
                  s.loopMedianMs()),
              String.format(Locale.US, "<= %.1f ms", firstEnableLimitMs),
              "WARN",
              String.format(
                  Locale.US,
                  "First Autonomous loop spiked to %.2f ms (exceeding dynamic <= %.1f ms threshold)"
                      + " due to cold JVM C2 JIT compilation.",
                  s.firstEnablePeakMs(),
                  firstEnableLimitMs),
              "Decision: Add dummy warmup iterations for PathPlanner trajectory follower,"
                  + " ShotCalculator, and ZeroPriorBootstrapSolver inside robotInit()."));
    }

    if (Double.isFinite(s.odometryJitterMaxMs()) && s.odometryJitterMaxMs() > 1.5) {
      String odomDecision =
          isSystemCore
              ? "Decision: Pin PhoenixOdometryThread to Core 3 (taskset -c 3) away from Linux"
                  + " USB/Network interrupt handlers on Core 0."
              : (isRoboRio
                  ? "Decision: Verify CANivore USB bandwidth and lower non-critical TalonFX status"
                      + " frame rates on Drivetrain bus."
                  : "Decision: Verify CAN bus bandwidth and lower non-critical TalonFX status frame"
                      + " rates.");
      out.add(
          new WatchDecision(
              "1. Loop & Thread Timing",
              "250 Hz Odometry Thread Jitter",
              String.format(Locale.US, "±%.2f ms around 4.0 ms", s.odometryJitterMaxMs()),
              "<= ±1.50 ms",
              s.odometryJitterMaxMs() > 2.5 ? "CRITICAL" : "WARN",
              "250 Hz PhoenixOdometryThread experienced scheduling jitter.",
              odomDecision));
    }
  }

  private static void evaluateSocketCanAndSoftIrq(FluxSystemSnapshot s, List<WatchDecision> out) {
    for (CanInterfaceStats can : s.canInterfaces()) {
      boolean isOddSpiSharedPort =
          "can_s1".equalsIgnoreCase(can.iface()) || "can_s3".equalsIgnoreCase(can.iface());
      if (isOddSpiSharedPort && (can.rxPackets() > 0 || can.txPackets() > 0)) {
        out.add(
            new WatchDecision(
                "2. SocketCAN & SPI Bus",
                "Forbidden Odd CAN FD Port Traffic (" + can.iface() + ")",
                String.format(
                    Locale.US, "rx=%d, tx=%d on %s", can.rxPackets(), can.txPackets(), can.iface()),
                "0 packets on can_s1 / can_s3",
                "CRITICAL",
                can.iface()
                    + " shares an internal 12,500 FPS SPI bus with an even port (SystemcoreTesting"
                    + " Issue #342).",
                "Decision: Move CAN harness from "
                    + can.iface()
                    + " to even port can_s0, can_s2, or can_s4 and update parameters.csv /"
                    + " mechanisms.csv."));
      }

      if (can.rxDropped() > 0 || can.rxOverErrors() > 0 || can.txDropped() > 0) {
        out.add(
            new WatchDecision(
                "2. SocketCAN & SPI Bus",
                "SocketCAN Drops / Overruns (" + can.iface() + ")",
                String.format(
                    Locale.US,
                    "rxDropped=%d, rxOver=%d, txDropped=%d",
                    can.rxDropped(),
                    can.rxOverErrors(),
                    can.txDropped()),
                "0 drops / overruns",
                can.rxOverErrors() > 10 || can.rxDropped() > 10 ? "CRITICAL" : "WARN",
                "MCP2518FD SPI RX/TX buffer overflowed on " + can.iface() + ".",
                "Decision: Reduce non-essential TalonFX status signal frequencies (e.g., motor"
                    + " temperature 50 Hz -> 4 Hz) in PhoenixSignals and verify CAN 1 / CAN 3 are"
                    + " empty."));
      }

      boolean badState =
          !"ERROR-ACTIVE".equalsIgnoreCase(can.canState())
              && !"UNKNOWN".equalsIgnoreCase(can.canState())
              && !"NOT MEASURED".equalsIgnoreCase(can.canState());
      if (badState || can.busErrorCount() > 0 || can.busRestarts() > 0) {
        out.add(
            new WatchDecision(
                "2. SocketCAN & SPI Bus",
                "CAN Error State / Bus-Off (" + can.iface() + ")",
                String.format(
                    Locale.US,
                    "state=%s, berr=%d, restarts=%d",
                    can.canState(),
                    can.busErrorCount(),
                    can.busRestarts()),
                "ERROR-ACTIVE, berr=0, restarts=0",
                "BUS-OFF".equalsIgnoreCase(can.canState()) || can.busRestarts() > 0 || badState
                    ? "CRITICAL"
                    : "WARN",
                "Physical CAN FD frame errors or bus-off transition detected on "
                    + can.iface()
                    + ".",
                "Decision: Pit Electrical Work Order — inspect 120-Ohm termination resistors,"
                    + " Weidmuller/Anderson CAN splices, and frayed twisted-pair stubs on "
                    + can.iface()
                    + " before next match (Issue #163)."));
      }
    }

    if (Double.isFinite(s.softIrqPct()) && s.softIrqPct() > 25.0) {
      out.add(
          new WatchDecision(
              "2. SocketCAN & SPI Bus",
              "Kernel softirq & SPI Interrupt Load",
              String.format(
                  Locale.US,
                  "softirq=%s, hardirq=%s",
                  FluxSystemSnapshot.formatMetric(s.softIrqPct(), "%.1f", "%"),
                  FluxSystemSnapshot.formatMetric(s.hardIrqPct(), "%.1f", "%")),
              "softirq <= 25.0%",
              s.softIrqPct() > 35.0 ? "CRITICAL" : "WARN",
              "Linux kernel softirq processing (SPI SocketCAN + USB UVC cameras) is saturating"
                  + " CPU0.",
              "Decision: Balance CAN status frame rates or lower OV9281 USB camera capture rate"
                  + " from 90 FPS -> 60 FPS."));
    }
  }

  private static void evaluateCpuThermalAndPower(
      FluxSystemSnapshot s, boolean hasSnapshotFile, List<WatchDecision> out) {
    if (Double.isFinite(s.totalCpuPct())
        && Double.isFinite(s.javaProcessCpuPct())
        && s.totalCpuPct() > 80.0
        && s.javaProcessCpuPct() < 30.0) {
      out.add(
          new WatchDecision(
              "3. CPU, Vision & Thermal",
              "Java CPU % vs. Native Vision Daemon CPU %",
              String.format(
                  Locale.US,
                  "Total=%s (Java=%s, Vision C++=%s)",
                  FluxSystemSnapshot.formatMetric(s.totalCpuPct(), "%.1f", "%"),
                  FluxSystemSnapshot.formatMetric(s.javaProcessCpuPct(), "%.1f", "%"),
                  FluxSystemSnapshot.formatMetric(s.visionDaemonCpuPct(), "%.1f", "%")),
              "Total CPU <= 80.0%",
              "WARN",
              "Native C++ limelightsc0..3 AprilTag daemons (not Java robot code) are saturating the"
                  + " Cortex-A76 cores.",
              "Decision: Enable 2x detector decimation during Teleop or reduce camera FPS in"
                  + " cameras.csv."));
    }

    boolean hasThrottled = s.throttledFlags() >= 0;
    boolean thermalThrottled = hasThrottled && (s.throttledFlags() & 0x40004) != 0;
    boolean freqThrottled =
        hasSnapshotFile
            && s.isSystemCore()
            && Double.isFinite(s.cpuFreqMHz())
            && s.cpuFreqMHz() > 0.0
            && s.cpuFreqMHz() < 2000.0;
    boolean tempHigh = Double.isFinite(s.cpuTempC()) && s.cpuTempC() >= 80.0;
    if (tempHigh || thermalThrottled || freqThrottled) {
      out.add(
          new WatchDecision(
              "3. CPU, Vision & Thermal",
              "CPU Die Temperature & CM5 Thermal Throttling",
              String.format(
                  Locale.US,
                  "%s @ %s (throttled=%s)",
                  FluxSystemSnapshot.formatMetric(s.cpuTempC(), "%.1f", " °C"),
                  FluxSystemSnapshot.formatMetric(s.cpuFreqMHz(), "%.0f", " MHz"),
                  FluxSystemSnapshot.formatHexFlags(s.throttledFlags())),
              "< 80.0 °C, 2400 MHz, 0x0",
              (Double.isFinite(s.cpuTempC()) && s.cpuTempC() >= 85.0)
                      || (hasThrottled && (s.throttledFlags() & 0x4) != 0)
                  ? "CRITICAL"
                  : "WARN",
              "SoC reached thermal throttle threshold inside electronics enclosure.",
              "Decision: Add a cooling fan over controller heatsink or throttle idle camera"
                  + " processing while Disabled after PreMatchCalibrator locks."));
    }

    boolean underVoltage = hasThrottled && (s.throttledFlags() & 0x10001) != 0;
    if (underVoltage) {
      out.add(
          new WatchDecision(
              "3. CPU, Vision & Thermal",
              "CM5 5V Rail Undervoltage Sticky Bit",
              String.format(Locale.US, "throttled=0x%x (5V droop bit set)", s.throttledFlags()),
              "0x0 (No 5V rail droop)",
              (s.throttledFlags() & 0x1) != 0 ? "CRITICAL" : "WARN",
              "SystemCore internal 5V rail drooped below threshold (distinct from 12V battery"
                  + " sag).",
              "Decision: Check USB 3.0 camera 5V current draw and 3.3V/5V SmartIO sensors for"
                  + " shorts or regulator overload."));
    }
  }

  private static void evaluateJvmAndGc(
      FluxSystemSnapshot s, boolean isSystemCore, boolean isRoboRio, List<WatchDecision> out) {
    if (Double.isFinite(s.heapAllocRateMbPerSec()) && s.heapAllocRateMbPerSec() > 2.0) {
      out.add(
          new WatchDecision(
              "4. JVM Memory & GC",
              "Heap Sawtooth Allocation Rate",
              String.format(Locale.US, "%.2f MB/s", s.heapAllocRateMbPerSec()),
              "<= 2.00 MB/s",
              s.heapAllocRateMbPerSec() > 5.0 ? "CRITICAL" : "WARN",
              "High per-loop object allocation rate while Enabled causing frequent GC sawtooth"
                  + " cycles.",
              "Decision: Inspect recent student commands for per-loop Stream, Optional, String"
                  + " concatenation, or array allocations in execute()/periodic()."));
    }

    if (s.gcCorrelatedLoopSpikes() > 0) {
      String gcDecision =
          isSystemCore
              ? "Decision: Update JVM launch flags in build.gradle to -XX:+UseZGC"
                  + " -XX:+AlwaysPreTouch -Xms512m -Xmx512m."
              : (isRoboRio
                  ? "Decision: Keep -XX:+UseSerialGC on 32-bit roboRIO 2.0 (never enable 64-bit ZGC"
                      + " or -Xms512m) and eliminate per-loop object allocations in periodic()."
                  : "Decision: Controller profile is UNKNOWN — keep conservative GC settings (use"
                      + " -XX:+UseSerialGC on 32-bit roboRIO; verify platform before enabling"
                      + " 64-bit GC flags) and eliminate per-loop object allocations in"
                      + " periodic().");
      out.add(
          new WatchDecision(
              "4. JVM Memory & GC",
              "GC Pause <-> Loop Overrun Correlation",
              String.format(
                  Locale.US,
                  "%d loop overruns aligned with GC (%s GCs, %s total)",
                  s.gcCorrelatedLoopSpikes(),
                  FluxSystemSnapshot.formatCounter(s.gcCount(), ""),
                  FluxSystemSnapshot.formatMetric(s.gcTotalPauseMs(), "%.1f", " ms")),
              "0 GC-induced loop overruns",
              s.gcCorrelatedLoopSpikes() >= 3 ? "CRITICAL" : "WARN",
              "JVM Garbage Collection pauses directly caused control loop overruns.",
              gcDecision));
    }
  }

  private static void evaluateStorageAndPmu(
      FluxSystemSnapshot s,
      boolean hasSnapshotFile,
      boolean evaluateStorage,
      List<WatchDecision> out) {
    double minFreeMb =
        FluxSystemSnapshotParser.minFinite(
            s.freeStorageMb(), s.internalFreeStorageMb(), s.usbFreeStorageMb());
    boolean lowInternalStorage =
        evaluateStorage
            && Double.isFinite(s.internalFreeStorageMb())
            && s.internalFreeStorageMb() < 400.0;
    boolean lowUsbStorage =
        evaluateStorage && Double.isFinite(s.usbFreeStorageMb()) && s.usbFreeStorageMb() < 400.0;
    boolean lowFreeStorage = evaluateStorage && Double.isFinite(minFreeMb) && minFreeMb < 400.0;
    boolean highIoWait = Double.isFinite(s.ioWaitPct()) && s.ioWaitPct() > 5.0;
    boolean highLogLatency =
        Double.isFinite(s.logWriteLatencyMaxMs()) && s.logWriteLatencyMaxMs() > 25.0;
    if (hasSnapshotFile && (lowFreeStorage || highIoWait || highLogLatency)) {
      String storageMeasured;
      if (Double.isFinite(s.internalFreeStorageMb()) || Double.isFinite(s.usbFreeStorageMb())) {
        storageMeasured =
            String.format(
                Locale.US,
                "Internal=%s, USB=%s, iowait=%s, writeMax=%s",
                FluxSystemSnapshot.formatMetric(s.internalFreeStorageMb(), "%.0f", " MB"),
                FluxSystemSnapshot.formatMetric(s.usbFreeStorageMb(), "%.0f", " MB"),
                FluxSystemSnapshot.formatMetric(s.ioWaitPct(), "%.1f", "%"),
                FluxSystemSnapshot.formatMetric(s.logWriteLatencyMaxMs(), "%.1f", " ms"));
      } else {
        storageMeasured =
            String.format(
                Locale.US,
                "Free=%s, iowait=%s, writeMax=%s",
                FluxSystemSnapshot.formatMetric(s.freeStorageMb(), "%.0f", " MB"),
                FluxSystemSnapshot.formatMetric(s.ioWaitPct(), "%.1f", "%"),
                FluxSystemSnapshot.formatMetric(s.logWriteLatencyMaxMs(), "%.1f", " ms"));
      }
      String storageSummary =
          lowInternalStorage && !lowUsbStorage
              ? "Internal flash (/home/lvuser) is low even though USB (/U/logs) has space."
              : "Storage pressure or disk write latency spikes detected during match logging.";
      out.add(
          new WatchDecision(
              "5. Storage & eMMC I/O",
              "Flash Free Space & Log I/O Wait",
              storageMeasured,
              "Free >= 400 MB (internal & USB), iowait <= 5.0%",
              (evaluateStorage && Double.isFinite(minFreeMb) && minFreeMb < 150.0)
                  ? "CRITICAL"
                  : "WARN",
              storageSummary,
              "Decision: Clean old robot logs on /home/lvuser/logs or /U/logs and verify"
                  + " SignalLogger.enableAutoLogging(false) is active."));
    }

    boolean lowIpc = Double.isFinite(s.ipc()) && s.ipc() > 0.0 && s.ipc() < 0.80;
    boolean highL1d = Double.isFinite(s.l1dCacheMissPct()) && s.l1dCacheMissPct() > 8.0;
    boolean highLlc = Double.isFinite(s.llcMissPct()) && s.llcMissPct() > 15.0;
    boolean highCtx = s.involuntaryContextSwitches() > 500L;
    if (hasSnapshotFile && (lowIpc || highL1d || highLlc || highCtx)) {
      out.add(
          new WatchDecision(
              "6. ARMv8 Hardware PMU",
              "Cortex-A76 IPC, L3 Cache Misses & Context Switches",
              String.format(
                  Locale.US,
                  "IPC=%s, L1D Miss=%s, LLC Miss=%s, InvolCtxSw=%s",
                  FluxSystemSnapshot.formatMetric(s.ipc(), "%.2f", ""),
                  FluxSystemSnapshot.formatMetric(s.l1dCacheMissPct(), "%.1f", "%"),
                  FluxSystemSnapshot.formatMetric(s.llcMissPct(), "%.1f", "%"),
                  FluxSystemSnapshot.formatCounter(s.involuntaryContextSwitches(), "")),
              "IPC >= 0.80, L1D <= 8.0%, LLC Miss <= 15.0%, InvolCtxSw <= 500",
              "WARN",
              "4x OV9281 camera pipelines are thrashing the shared 2 MB L3 cache or preempting"
                  + " real-time threads.",
              "Decision: Isolate Core 3 (isolcpus=3 / taskset) for the Java robot process + 250 Hz"
                  + " odometry thread and pin limelightsc0..3 daemons to Cores 0-2."));
    }
  }
}
