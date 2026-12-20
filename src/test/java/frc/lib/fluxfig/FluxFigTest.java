package frc.lib.fluxfig;

import frc.lib.fluxfig.FluxFig.ActiveProfileDirective;
import frc.lib.fluxfig.FluxFig.AprilTagSpec;
import frc.lib.fluxfig.FluxFig.BatterySpec;
import frc.lib.fluxfig.FluxFig.CameraSpec;
import frc.lib.fluxfig.FluxFig.DefaultValue;
import frc.lib.fluxfig.FluxFig.InMemoryTuningBackend;
import frc.lib.fluxfig.FluxFig.MechanismSpec;
import frc.lib.fluxfig.FluxFig.Mode;
import frc.lib.fluxfig.FluxFig.ReleaseEntry;
import frc.lib.fluxfig.FluxFig.RowKey;
import frc.lib.fluxfig.FluxFig.Tunable;
import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.OutputStream;
import java.io.PrintStream;
import java.nio.ByteBuffer;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.time.Clock;
import java.time.Instant;
import java.time.ZoneOffset;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.stream.Stream;

/**
 * Zero-dependency unit and integration test suite for {@link FluxFig} (run via {@code java -ea
 * frc.lib.fluxfig.FluxFigTest} in {@code ./scripts/build.sh}, {@code scripts\build.bat}, or {@code
 * ./gradlew test}).
 */
public final class FluxFigTest {

  public enum GravityMode {
    NONE,
    ELEVATOR_STATIC,
    ARM_COSINE
  }

  public enum ShotPreset {
    SHORT,
    MID,
    LONG
  }

  public record ElevatorPreset(
      String robot,
      @RowKey String presetName,
      @Tunable double carriageMeters,
      @Tunable double armAngleDeg,
      @DefaultValue("0.0") double wristAngleDeg) {}

  public record ShotRow(
      String robot,
      @RowKey ShotPreset preset,
      double distanceMeters,
      @Tunable double shooterRps,
      @Tunable double hoodRot,
      @Tunable double feederRps,
      @DefaultValue("45.0") double indexerRps) {}

  public record TypedMechRow(String robot, String mechanism, GravityMode gravityType) {}

  public record SeasonRangeRow(
      double distanceMeters, double shooterRps, double hoodRotations, double timeOfFlightSec) {}

  private static final List<Path> TEMP_PATHS = new ArrayList<>();

  private FluxFigTest() {}

  private static Path createTempDir(String prefix) throws IOException {
    Path dir = Files.createTempDirectory(prefix);
    TEMP_PATHS.add(dir);
    return dir;
  }

  private static Path createTempFile(String prefix, String suffix) throws IOException {
    Path file = Files.createTempFile(prefix, suffix);
    TEMP_PATHS.add(file);
    return file;
  }

  private static void cleanupTempPaths() {
    for (Path root : TEMP_PATHS) {
      if (!Files.exists(root)) {
        continue;
      }
      try (Stream<Path> walk = Files.walk(root)) {
        walk.sorted(Comparator.reverseOrder())
            .forEach(p -> {
              try {
                Files.deleteIfExists(p);
              } catch (IOException ignored) {
              }
            });
      } catch (IOException ignored) {
      }
    }
  }

  private static void check(boolean condition, String message) {
    if (!condition) {
      throw new AssertionError(message);
    }
  }

  public static void main(String[] args) throws Exception {
    int passed = 0;
    try {
      testOneCellControllerFallbackAndCrlfDeterministicSha256();
      passed++;
      testStrictHardwareSafetyValidationAcrossMechanismsParametersAndCameras();
      passed++;
      testSchemaFreeRecordBindingColumnReorderAndReleasesLedger();
      passed++;
      testLiveOverridesPrecedenceAndEffectiveSnapshot();
      passed++;
      testAtomicCsvWriteBackAndEffectiveSnapshotRoundTrip();
      passed++;
      testTuningVsProductionModeDistanceTableInterpolationAndReleaseHarvest();
      passed++;
      testResolvedCanBusCollisionValidationHierarchicalTableOverrideAndBatterySave();
      passed++;
      testSharedFluxSystemSnapshotAndFluxWpiLogCodec();
      passed++;
      testWpiLogLongUptimeAndShortBufferGuards();
      passed++;
      testRoboRio2SnapshotCaptureParsingAndEvaluation();
      passed++;
      testHardwareSafetyValidatorBypassesClosed();
      passed++;
      testMultiConfigPresetsActiveProfileChannelAndTargetedCellTuning();
      passed++;
      testWpiLogControlFinishAndExtendedStructTypes();
      passed++;
      testRequiredSwerveParametersRejectBlankEffectiveValues();
      passed++;
      testRangeTableBlankCellsMissingSwerveDriveFlAndInvalidFieldProfile();
      passed++;
      testEachCurrentLimitRuleRejectsAloneWithExactMessage();
      passed++;
      testParameterCurrentCapsRejectAtBoundary();
      passed++;
      testAprilTagsSpecFieldBoundsAndMechanismMoiKgM2();
      passed++;
      testFluxJsonEscapingFormattingAndFlatObjectParsing();
      passed++;
      testFluxContractsFailClosedRoundTrip();
      passed++;
      testStrictPresetKeysAndParameterBoundsPt15();
      passed++;
      testUnifiedStructuralKeySetsAndSwerveTuningGuardsPt18();
      passed++;
      testProfileOverrideIsolationOverlaySnapshotsPromoteTuningAndCsvRfc4180();
      passed++;
      testReloadValidationExpectedShaProductionLockAndWpiLogFlushAndEdgeCases();
      passed++;
      testSnapshotWarmupTraceUnknownProfileAndUsbMountCheck();
      passed++;
      testFluxFigMainCliValidationAndCommands();
      passed++;
      testAllMainSourceFilesUnder800Lines();
      passed++;
      System.out.println("FluxFigTest: ALL " + passed + " TESTS PASSED");
    } finally {
      cleanupTempPaths();
    }
  }

  private static void testOneCellControllerFallbackAndCrlfDeterministicSha256() throws Exception {
    Path tmpLf = createTempDir("fluxfig-test-lf");
    String paramsLf =
        """
        key,DEFAULT,@COMP_2027,COMP_2027:roborio_fallback,CORAL
        controllerProfile,ROBORIO_CANIVORE_2026,SYSTEMCORE_2027,ROBORIO_CANIVORE_2026,ROBORIO_CANIVORE_2026
        driveCanBus,Drivetrain,can_s0,Drivetrain,CANdace
        mechCanBus,Mech,can_s2,Mech,rio
        loopPeriodSec,0.020,0.005,0.020,0.020
        """;
    String mechsLf =
        """
        robot,mechanism,motorId,canBus,statorLimitAmps,supplyLimitAmps,slipCurrentAmps,gravityType,kP,kI,kD,kS,kV,kA,kG,minPosRot,maxPosRot,followerMotorId,invertFollower,motorInverted,gearRatio
        COMP_2027,DriveFL,1,can_s0,60.0,40.0,60.0,None,0.12,0.0,0.0,0.14,0.118,0.015,0.0,-1000,1000,-1,false,false,6.12
        COMP_2027,Elevator,10,can_s2,60.0,40.0,60.0,Elevator_Static,2.4,0.0,0.1,0.18,0.12,0.02,0.38,0.0,42.0,11,true,true,12.5
        """;
    String camsLf =
        """
        robot,cameraName,portIndex,xMeters,yMeters,zMeters,rollDeg,pitchDeg,yawDeg,stdDevScalar
        COMP_2027,limelightsc0,0,0.285,0.000,0.520,0.0,18.0,0.0,1.00
        """;
    String rangeLf =
        """
        distanceMeters,shooterRps,hoodRotations,timeOfFlightSec
        2.0,34.0,2.40,0.32
        4.0,39.5,6.45,0.54
        """;
    String batsLf =
        """
        batteryName,qrCode,purchaseYear,nominalRintMilliOhms,maxAllowedRintMilliOhms
        2026-B01,FLUX-BAT-2026-B01,2026,15.2,22.0
        """;

    Files.writeString(tmpLf.resolve("parameters.csv"), paramsLf, StandardCharsets.UTF_8);
    Files.writeString(tmpLf.resolve("mechanisms.csv"), mechsLf, StandardCharsets.UTF_8);
    Files.writeString(tmpLf.resolve("cameras.csv"), camsLf, StandardCharsets.UTF_8);
    Files.writeString(tmpLf.resolve("range_table.csv"), rangeLf, StandardCharsets.UTF_8);
    Files.writeString(tmpLf.resolve("batteries.csv"), batsLf, StandardCharsets.UTF_8);

    FluxFig fig = FluxFig.load(tmpLf);
    check(
        "DEFAULT".equals(fig.getActiveProfile()),
        "Default profile should be DEFAULT, got " + fig.getActiveProfile());
    check(fig.getMode() == Mode.PRODUCTION, "Default mode should be PRODUCTION");
    check("ROBORIO_CANIVORE_2026".equals(fig.getString("controllerProfile")), "Default controller");
    check(fig.getConfigSha256().length() == 8, "Expected 8-char hex SHA-256");
    check(fig.validateStrict().isEmpty(), "Expected 0 validation errors on valid config");

    // Verify Windows CRLF (\r\n) and UTF-8 BOM (\uFEFF) produce the exact same ConfigSHA256 as LF
    Path tmpCrlf = createTempDir("fluxfig-test-crlf");
    Files.writeString(
        tmpCrlf.resolve("parameters.csv"),
        "\uFEFF" + paramsLf.replace("\n", "\r\n"),
        StandardCharsets.UTF_8);
    Files.writeString(
        tmpCrlf.resolve("mechanisms.csv"),
        "\uFEFF" + mechsLf.replace("\n", "\r\n"),
        StandardCharsets.UTF_8);
    Files.writeString(
        tmpCrlf.resolve("cameras.csv"), camsLf.replace("\n", "\r\n"), StandardCharsets.UTF_8);
    Files.writeString(
        tmpCrlf.resolve("range_table.csv"), rangeLf.replace("\n", "\r\n"), StandardCharsets.UTF_8);
    Files.writeString(
        tmpCrlf.resolve("batteries.csv"), batsLf.replace("\n", "\r\n"), StandardCharsets.UTF_8);
    FluxFig figCrlf = FluxFig.load(tmpCrlf);
    check(
        fig.getConfigSha256().equals(figCrlf.getConfigSha256()),
        "CRLF + UTF-8 BOM and LF files must produce identical ConfigSHA256");

    fig.setActiveProfile("COMP_2027");
    check("SYSTEMCORE_2027".equals(fig.getString("controllerProfile")), "COMP_2027 controller");
    check("can_s0".equals(fig.getString("driveCanBus")), "COMP_2027 driveCanBus");
    check(Math.abs(fig.getDouble("loopPeriodSec") - 0.005) < 1e-6, "COMP_2027 loopPeriodSec");
    MechanismSpec scElev = fig.getMechanismSpec("Elevator");
    check("can_s2".equals(scElev.canBus()), "COMP_2027 Elevator uses SystemCore can_s2");
    check(scElev.followerMotorId() == 11, "COMP_2027 Elevator followerMotorId 11");
    check(scElev.invertFollower(), "COMP_2027 Elevator invertFollower true");
    check(scElev.motorInverted(), "COMP_2027 Elevator motorInverted true");
    check(Math.abs(scElev.gearRatio() - 12.5) < 1e-6, "COMP_2027 Elevator gearRatio 12.5");

    // Switching to COMP_2027:roborio_fallback must automatically remap MechanismSpec.canBus()
    // from can_s0/can_s2 to Drivetrain/Mech without duplicating rows in mechanisms.csv!
    fig.setActiveProfile("COMP_2027:roborio_fallback");
    check(
        "ROBORIO_CANIVORE_2026".equals(fig.getString("controllerProfile")),
        "Fallback controllerProfile");
    check("Drivetrain".equals(fig.getString("driveCanBus")), "Fallback driveCanBus");
    check(Math.abs(fig.getDouble("loopPeriodSec") - 0.020) < 1e-6, "Fallback loopPeriodSec");
    check(
        "Drivetrain".equals(fig.getMechanismSpec("DriveFL").canBus()),
        "COMP_2027:roborio_fallback DriveFL must auto-remap can_s0 -> Drivetrain");
    check(
        "Mech".equals(fig.getMechanismSpec("Elevator").canBus()),
        "COMP_2027:roborio_fallback Elevator must auto-remap can_s2 -> Mech");

    // Verify getMechanismSpec and getCamerasForRobot inherit across <Profile>:<Overlay> and
    // @Profile
    check(fig.getMechanismSpec("Elevator").motorId() == 10, "Active profile fallback mechanism");
    check(
        fig.getMechanismSpec("COMP_2027:roborio_fallback", "Elevator").motorId() == 10,
        "Overlay profile fallback mechanism");
    check(
        fig.getMechanismSpec("@COMP_2027", "Elevator").motorId() == 10,
        "@Profile fallback mechanism");
    check(fig.getCamerasForActiveProfile().size() == 1, "Active profile fallback cameras");
    check(
        fig.getCamerasForRobot("COMP_2027:roborio_fallback").size() == 1,
        "Overlay profile fallback cameras");
    check(fig.getCamerasForRobot("@COMP_2027").size() == 1, "@Profile fallback cameras");
    check(fig.getTable("range_table", SeasonRangeRow.class).size() == 2, "Range table rows");
    check(fig.getBatteries().containsKey("2026-B01"), "Battery present");
  }

  private static void testStrictHardwareSafetyValidationAcrossMechanismsParametersAndCameras()
      throws Exception {
    Path tmpDir = createTempDir("fluxfig-test-invalid");
    Files.writeString(
        tmpDir.resolve("parameters.csv"),
        """
        key,DEFAULT,COMP_2027
        controllerProfile,SYSTEMCORE_2027,SYSTEMCORE_2027
        swerveCanBus,can_s0,can_s3
        driveStatorLimitAmps,60.0,95.0
        driveStatorLimitAmps,60.0,60.0
        """,
        StandardCharsets.UTF_8);
    Files.writeString(
        tmpDir.resolve("mechanisms.csv"),
        """
        robot,mechanism,motorId,canBus,statorLimitAmps,supplyLimitAmps,slipCurrentAmps,gravityType,kP,kI,kD,kS,kV,kA,kG,minPosRot,maxPosRot,followerMotorId
        COMP_2027,BadSlipDrive,1,can_s0,60.0,40.0,120.0,None,0.1,0,0,0,0,0,0,0,1,-1
        COMP_2027,OddBusMech,2,can_s1,60.0,40.0,60.0,None,0.1,0,0,0,0,0,0,0,1,-1
        COMP_2027,DupIdMech,1,can_s0,60.0,40.0,60.0,None,0.1,0,0,0,0,0,0,10,-5,-1
        COMP_2027,DupIdMech,4,can_s0,60.0,40.0,60.0,BadGravityType,0.1,0,0,0,0,0,0,0,5,-1
        COMP_2027,TypoCurrentMech,6,can_s2,60A,40.0,60.0,None,0.1,0,0,0,0,0,0,0,5,-1
        COMP_2027,SelfFollowerMech,8,can_s2,60.0,40.0,60.0,None,0.1,0,0,0,0,0,0,0,5,8
        """,
        StandardCharsets.UTF_8);
    Files.writeString(
        tmpDir.resolve("cameras.csv"),
        """
        robot,cameraName,portIndex,xMeters,yMeters,zMeters,rollDeg,pitchDeg,yawDeg,stdDevScalar
        COMP_2027,limelightsc0,0,0.28,0.0,0.52,0,15,0,1.0
        COMP_2027,limelightsc1,0,0.24,0.2,0.52,0,15,25,1.0
        COMP_2027,limelightsc4,4,0.20,-0.2,0.52,0,15,-25,1.0
        """,
        StandardCharsets.UTF_8);
    Files.writeString(
        tmpDir.resolve("batteries.csv"),
        """
        batteryName,qrCode,purchaseYear,nominalRintMilliOhms,maxAllowedRintMilliOhms
        2026-B01,QR-1,2026,15.0,22.0
        2026-B01,QR-1,2026,28.0,22.0
        """,
        StandardCharsets.UTF_8);

    FluxFig fig = FluxFig.load(tmpDir);
    fig.setOverride("COMP_2027", "overrideStatorLimitAmps", 85.0);
    fig.setOverride("COMP_2027", "overrideCanBus", "can_s1");
    fig.setTableCellOverride("mechanisms", "COMP_2027", "OddBusMech", "kP", 0.25);
    List<String> errors = fig.validateStrict();
    check(
        errors.stream().anyMatch(e -> e.contains("duplicate parameter key 'driveStatorLimitAmps'")),
        "Expected duplicate parameter key error in: " + errors);
    check(
        errors.stream()
            .anyMatch(e ->
                e.contains("mechanisms.csv [row 5, col 'statorLimitAmps']: invalid number '60A'")),
        "Expected exact row/column parse diagnostic in: " + errors);
    check(
        errors.stream().anyMatch(e -> e.contains("invalid gravityType 'BadGravityType'")),
        "Expected invalid gravityType diagnostic in: " + errors);
    check(
        errors.stream().anyMatch(e -> e.contains("SystemCore requires USB portIndex in [0, 3]")),
        "Expected SystemCore USB portIndex [0, 3] bound check in: " + errors);
    check(
        errors.stream()
            .anyMatch(e -> e.contains("followerMotorId (8) cannot equal leader motorId (8)")),
        "Expected leader == follower motorId check in: " + errors);
    check(
        errors.size() >= 17,
        "Expected at least 17 safety/parse errors, got (" + errors.size() + "): " + errors);
  }

  private static void testSchemaFreeRecordBindingColumnReorderAndReleasesLedger() throws Exception {
    Path tmpDir = createTempDir("fluxfig-test-schemafree");
    Files.writeString(
        tmpDir.resolve("parameters.csv"),
        "Key,DEFAULT,COMP_2027\nloopPeriodMs,20,5\n",
        StandardCharsets.UTF_8);
    // Reordered columns in mechanisms.csv + extra notes column to verify header-based binding
    // and @DefaultValue optional fields (followerMotorId=-1, invertFollower=false,
    // motorInverted=false, gearRatio=1.0)
    Files.writeString(
        tmpDir.resolve("mechanisms.csv"),
        """
        mechanism,robot,canBus,motorId,statorLimitAmps,supplyLimitAmps,slipCurrentAmps,gravityType,kP,kI,kD,kS,kV,kA,kG,minPosRot,maxPosRot,notes
        Elevator,COMP_2027,can_s2,10,60.0,40.0,60.0,Elevator_Static,2.4,0.0,0.1,0.18,0.12,0.02,0.38,0.0,42.0,Reordered columns test
        """,
        StandardCharsets.UTF_8);
    // Test snake_case header normalization (carriage_meters -> carriageMeters) and @DefaultValue on
    // wristAngleDeg
    Files.writeString(
        tmpDir.resolve("elevator_presets.csv"),
        """
        robot,preset_name,carriage_meters,arm_angle_deg
        COMP_2027,L1,0.15,10.0
        COMP_2027,L4,1.22,-28.5
        FUEL,STOW,0.0,0.0
        """,
        StandardCharsets.UTF_8);

    FluxFig fig = FluxFig.load(tmpDir, "COMP_2027");
    String sha = fig.getConfigSha256();
    check(fig.getTableNames().contains("elevator_presets"), "Contains elevator_presets table");
    MechanismSpec elev = fig.getMechanismSpec("COMP_2027", "Elevator");
    check(elev.motorId() == 10, "Elevator motorId 10");
    check(elev.followerMotorId() == -1, "Default followerMotorId -1");
    check(!elev.invertFollower(), "Default invertFollower false");
    check(!elev.motorInverted(), "Default motorInverted false");
    check(Math.abs(elev.gearRatio() - 1.0) < 1e-6, "Default gearRatio 1.0");

    // Verify case-insensitive enum binding ("Elevator_Static" -> GravityMode.ELEVATOR_STATIC)
    List<TypedMechRow> typedMechs = fig.getTable("mechanisms", TypedMechRow.class);
    check(typedMechs.size() == 1, "Expected 1 typed mechanism row");
    check(
        typedMechs.get(0).gravityType() == GravityMode.ELEVATOR_STATIC,
        "Case-insensitive enum binding");

    List<ElevatorPreset> allPresets = fig.getTable("elevator_presets", ElevatorPreset.class);
    check(allPresets.size() == 3, "Expected 3 total rows, got " + allPresets.size());

    List<ElevatorPreset> compPresets =
        fig.getTable("elevator_presets", "COMP_2027:roborio_fallback", ElevatorPreset.class);
    check(compPresets.size() == 2, "Expected 2 COMP_2027 rows, got " + compPresets.size());
    check("L4".equals(compPresets.get(1).presetName()), "L4 preset name");
    check(Math.abs(compPresets.get(1).carriageMeters() - 1.22) < 1e-6, "L4 carriageMeters");
    check(
        Math.abs(compPresets.get(1).wristAngleDeg() - 0.0) < 1e-6,
        "@DefaultValue wristAngleDeg 0.0");

    // Add releases.csv ledger and verify that it matches the existing ConfigSHA256 without
    // changing the ConfigSHA256 itself.
    Files.writeString(
        tmpDir.resolve("releases.csv"),
        "version,configSha256,timestamp,author,notes\n"
            + "v3,"
            + sha
            + ",2026-10-23T01:00:00Z,mentor,\"Validated L1-L4 elevator presets\"\n",
        StandardCharsets.UTF_8);
    fig.reload();
    check(
        sha.equals(fig.getConfigSha256()),
        "releases.csv ledger should not alter active ConfigSHA256");
    check(fig.getMatchingRelease().isPresent(), "Matching release present");
    check(("v3 (" + sha + ")").equals(fig.getEffectiveVersion()), "Effective version matches v3");
  }

  private static void testLiveOverridesPrecedenceAndEffectiveSnapshot() throws Exception {
    Path tmpDir = createTempDir("fluxfig-test-overrides");
    Files.writeString(
        tmpDir.resolve("parameters.csv"),
        """
        key,DEFAULT,COMP_2027,COMP_2027:roborio_fallback
        maxLinearSpeedMps,4.5,4.8,4.2
        Drive:kP,0.10,0.22,
        """,
        StandardCharsets.UTF_8);

    FluxFig fig = FluxFig.load(tmpDir, "COMP_2027");
    check(!fig.isModified(), "Initially unmodified");
    check(Math.abs(fig.getDouble("maxLinearSpeedMps") - 4.8) < 1e-6, "Initial maxLinearSpeedMps");

    // Override on base COMP_2027 profile and a key containing a colon ("Drive:kP")
    fig.setOverride("maxLinearSpeedMps", 5.1);
    fig.setOverride("Drive:kP", 0.28);
    check(fig.isModified(), "Modified after setOverride");
    check(
        Math.abs(fig.getDouble("maxLinearSpeedMps") - 5.1) < 1e-6, "Overridden maxLinearSpeedMps");
    check(Math.abs(fig.getDouble("Drive:kP") - 0.28) < 1e-6, "Overridden Drive:kP");
    check(fig.getEffectiveVersion().endsWith("-MODIFIED"), "Effective version ends with -MODIFIED");

    // Switching to COMP_2027:roborio_fallback should use the specific CSV overlay (4.2) for
    // maxLinearSpeedMps while inheriting the COMP_2027 override (0.28) for Drive:kP (which is
    // blank in the COMP_2027:roborio_fallback column)
    fig.setActiveProfile("COMP_2027:roborio_fallback");
    check(
        Math.abs(fig.getDouble("maxLinearSpeedMps") - 4.2) < 1e-6,
        "Specific overlay CSV cell must take precedence over parent profile override");
    check(
        Math.abs(fig.getDouble("Drive:kP") - 0.28) < 1e-6,
        "Blank overlay cell should inherit parent profile override");

    Map<String, String> diff = fig.getModifiedDiff();
    check("4.8 -> 5.1".equals(diff.get("COMP_2027.maxLinearSpeedMps")), "Diff maxLinearSpeedMps");
    check("0.22 -> 0.28".equals(diff.get("COMP_2027.Drive:kP")), "Diff Drive:kP");

    String snapshot = fig.getEffectiveSnapshot();
    check(
        snapshot.contains("# EffectiveVersion: " + fig.getEffectiveVersion()),
        "Snapshot EffectiveVersion");
    check(
        snapshot.contains("COMP_2027.maxLinearSpeedMps: 4.8 -> 5.1"),
        "Snapshot maxLinearSpeedMps diff");
    check(snapshot.contains("COMP_2027.Drive:kP: 0.22 -> 0.28"), "Snapshot Drive:kP diff");
    check(snapshot.contains("=== parameters.csv ==="), "Snapshot parameters.csv section");

    fig.clearOverrides();
    check(!fig.isModified(), "Unmodified after clearOverrides");
    fig.setActiveProfile("COMP_2027");
    check(Math.abs(fig.getDouble("maxLinearSpeedMps") - 4.8) < 1e-6, "Restored maxLinearSpeedMps");
  }

  private static void testAtomicCsvWriteBackAndEffectiveSnapshotRoundTrip() throws Exception {
    Path tmpDir = createTempDir("fluxfig-test-writeback");
    Files.writeString(
        tmpDir.resolve("parameters.csv"),
        """
        # Team 10413 Fleet Parameters
        key,DEFAULT,@COMP_2027
        controllerProfile,ROBORIO_CANIVORE_2026,SYSTEMCORE_2027
        wheelRadiusMeters,0.0508,0.0508
        """,
        StandardCharsets.UTF_8);
    Files.writeString(
        tmpDir.resolve("mechanisms.csv"),
        """
        # 2027 Mechanisms with custom notes column
        robot,mechanism,motorId,canBus,statorLimitAmps,supplyLimitAmps,slipCurrentAmps,gravityType,kP,kI,kD,kS,kV,kA,kG,minPosRot,maxPosRot,notes
        COMP_2027,ElevatorLeader,10,can_s2,60.0,40.0,60.0,ELEVATOR_STATIC,2.4,0.0,0.08,0.18,0.115,0.012,0.38,0.0,48.5,Primary cascade stage
        """,
        StandardCharsets.UTF_8);
    Files.writeString(
        tmpDir.resolve("cameras.csv"),
        """
        # Camera extrinsics solved by ZeroPriorBootstrapCmd
        robot,cameraName,portIndex,xMeters,yMeters,zMeters,rollDeg,pitchDeg,yawDeg,stdDevScalar
        COMP_2027,limelightsc0,0,0.280,0.000,0.510,0.0,15.0,0.0,1.00
        FUEL,OV9281-2,0,0.279,0.000,0.508,0.0,20.0,0.0,1.00
        """,
        StandardCharsets.UTF_8);

    FluxFig fig = FluxFig.load(tmpDir, "COMP_2027");
    fig.setOverride("wheelRadiusMeters", 0.0496);
    fig.setTableCellOverride("mechanisms", "COMP_2027", "ElevatorLeader", "kP", 2.75);

    String snapshot = fig.getEffectiveSnapshot();
    FluxFig rehydrated = FluxFig.fromEffectiveSnapshot(snapshot);
    check(
        fig.getConfigSha256().equals(rehydrated.getConfigSha256()),
        "Rehydrated ConfigSHA256 must match original");
    check(
        fig.getEffectiveVersion().equals(rehydrated.getEffectiveVersion()),
        "Rehydrated EffectiveVersion must match original");
    check(
        "COMP_2027".equals(rehydrated.getActiveProfile()),
        "Rehydrated ActiveProfile must match original");
    check(
        Math.abs(rehydrated.getDouble("wheelRadiusMeters") - 0.0496) < 1e-6,
        "Rehydrated runtime override must be preserved");
    check(
        Math.abs(rehydrated.getMechanismSpec("ElevatorLeader").kP() - 2.75) < 1e-6,
        "Rehydrated table cell override on ElevatorLeader.kP must be preserved");

    String shaBefore = fig.getConfigSha256();
    fig.persistOverridesToCsv();
    check(!fig.isModified(), "isModified() must be false after persistOverridesToCsv()");
    check(
        !shaBefore.equals(fig.getConfigSha256()),
        "ConfigSHA256 must update after persisting overrides to disk");
    String savedParamsText =
        Files.readString(tmpDir.resolve("parameters.csv"), StandardCharsets.UTF_8);
    String savedMechsText =
        Files.readString(tmpDir.resolve("mechanisms.csv"), StandardCharsets.UTF_8);
    check(
        savedParamsText.contains("# Team 10413 Fleet Parameters")
            && savedParamsText.contains("@COMP_2027"),
        "persistOverridesToCsv must preserve # comments and @COMP_2027 header prefix");
    check(
        savedMechsText.contains("# 2027 Mechanisms with custom notes column")
            && savedMechsText.contains("Primary cascade stage"),
        "persistOverridesToCsv must preserve # comments and custom 'notes' column in"
            + " mechanisms.csv");

    FluxFig reloaded = FluxFig.load(tmpDir, "COMP_2027");
    check(
        Math.abs(reloaded.getDouble("wheelRadiusMeters") - 0.0496) < 1e-6,
        "Reloaded parameters.csv must contain persisted wheelRadiusMeters");
    check(
        Math.abs(reloaded.getMechanismSpec("ElevatorLeader").kP() - 2.75) < 1e-6,
        "Reloaded mechanisms.csv must contain persisted ElevatorLeader.kP");

    fig.saveCameraSpecs(
        "COMP_2027",
        List.of(
            new CameraSpec(
                "COMP_2027", "limelightsc0", 0, 0.286, -0.004, 0.518, 0.2, 17.8, -0.4, 1.0),
            new CameraSpec(
                "COMP_2027", "limelightsc1", 1, 0.242, 0.262, 0.509, 0.0, 15.1, 29.8, 1.05)));
    check(fig.getCamerasForActiveProfile().size() == 2, "Expected 2 updated cameras for COMP_2027");
    check(
        fig.getCamerasForRobot("FUEL").size() == 1,
        "saveCameraSpecs for COMP_2027 must preserve FUEL camera rows");
    check(
        Files.readString(tmpDir.resolve("cameras.csv"), StandardCharsets.UTF_8)
            .contains("# Camera extrinsics solved by ZeroPriorBootstrapCmd"),
        "saveCameraSpecs must preserve leading # comments");

    String shaValid = fig.getConfigSha256();
    boolean unsafeRejected = false;
    try {
      fig.saveMechanismSpecs(
          "COMP_2027",
          List.of(
              new MechanismSpec(
                  "COMP_2027",
                  "ElevatorLeader",
                  10,
                  "can_s2",
                  90.0,
                  40.0,
                  60.0,
                  "ELEVATOR_STATIC",
                  2.4,
                  0.0,
                  0.08,
                  0.18,
                  0.115,
                  0.012,
                  0.38,
                  0.0,
                  48.5)));
    } catch (IllegalStateException expected) {
      unsafeRejected = true;
    }
    check(unsafeRejected, "saveMechanismSpecs must reject >60A stator current limit");
    check(
        shaValid.equals(FluxFig.load(tmpDir).getConfigSha256()),
        "Disk files must remain untouched after rejected saveMechanismSpecs");
  }

  private static void testTuningVsProductionModeDistanceTableInterpolationAndReleaseHarvest()
      throws Exception {
    Path laptopConfigDir = createTempDir("fluxfig-tuning-harvest");
    Files.writeString(
        laptopConfigDir.resolve("parameters.csv"),
        """
        # Operational parameters for FUEL & COMP_2027
        key,DEFAULT,FUEL
        controllerProfile,ROBORIO_CANIVORE_2026,ROBORIO_CANIVORE_2026
        swerveCanBus,Drivetrain,Drivetrain
        IntakeInSpeed,60.0,60.0
        """,
        StandardCharsets.UTF_8);
    Files.writeString(
        laptopConfigDir.resolve("range_table.csv"),
        """
        # Unified Shooting Preset & Distance Interpolation Table
        robot,preset,distanceMeters,shooterRps,hoodRot,feederRps,indexerRps
        FUEL,SHORT,1.35,33.3,0.0,40.0,45.0
        FUEL,MID,2.08,35.0,2.8,45.0,45.0
        FUEL,LONG,3.92,39.0,6.8,50.0,50.0
        """,
        StandardCharsets.UTF_8);

    FluxFig prodFig = FluxFig.loadProduction(laptopConfigDir, "FUEL");
    ReleaseEntry v1 = prodFig.recordRelease("v1", "boris", "Initial shooting table");
    check("v1".equals(v1.version()), "Expected v1 release");
    check(
        ("v1 (" + prodFig.getConfigSha256() + ")").equals(prodFig.getEffectiveVersion()),
        "Expected EffectiveVersion v1");

    ShotRow midPreset = prodFig.getRequiredRowByKey("range_table", ShotPreset.MID, ShotRow.class);
    check(Math.abs(midPreset.shooterRps() - 35.0) < 1e-6, "MID preset shooterRps 35.0");
    check(Math.abs(midPreset.hoodRot() - 2.8) < 1e-6, "MID preset hoodRot 2.8");

    // Interpolate halfway between MID (2.08 m, 35.0 RPS, 2.8 rot) and LONG (3.92 m, 39.0 RPS, 6.8
    // rot)
    // At d = 3.00 m (exact midpoint): shooterRps = 37.0, hoodRot = 4.8
    ShotRow interpMidLong =
        prodFig.interpolateTable("range_table", "distanceMeters", 3.00, ShotRow.class);
    check(
        Math.abs(interpMidLong.shooterRps() - 37.0) < 1e-6,
        "Expected interpolated shooterRps=37.0 at 3.00m, got " + interpMidLong.shooterRps());
    check(
        Math.abs(interpMidLong.hoodRot() - 4.8) < 1e-6,
        "Expected interpolated hoodRot=4.8 at 3.00m, got " + interpMidLong.hoodRot());

    InMemoryTuningBackend dashboard = new InMemoryTuningBackend();
    Path tmpSnapshotFile = createTempFile("fluxfig-tuned-snapshot", ".txt");
    prodFig.setTmpTunedSnapshotPath(tmpSnapshotFile);

    Files.writeString(
        laptopConfigDir.resolve(FluxFig.ACTIVE_PROFILE_FILE),
        FluxFig.formatActiveProfileDirective("FUEL", Mode.TUNING, prodFig.getConfigSha256()),
        StandardCharsets.UTF_8);
    prodFig.enableTuning(dashboard);
    prodFig.reload();
    check(prodFig.getMode() == Mode.TUNING, "Expected Mode.TUNING from active-profile.txt");

    // Bind range_table in TUNING mode -> automatically publishes @Tunable columns to dashboard
    prodFig.bindTable("range_table", "FUEL", ShotRow.class);
    Map<String, String> topics = dashboard.getPublishedTopics();
    check(
        "35.0".equals(topics.get("/FluxFig/Tuning/range_table/MID/shooterRps")),
        "Expected published /FluxFig/Tuning/range_table/MID/shooterRps=35.0");
    check(
        "60.0".equals(topics.get("/FluxFig/Tuning/parameters/IntakeInSpeed")),
        "Expected published /FluxFig/Tuning/parameters/IntakeInSpeed=60.0");
    check(
        !topics.containsKey("/FluxFig/Tuning/parameters/controllerProfile"),
        "Structural parameter controllerProfile must NOT be published as tunable");

    dashboard.putFromDashboard("range_table/MID/shooterRps", 36.5);
    dashboard.putFromDashboard("range_table/MID/hoodRot", 3.1);
    dashboard.putFromDashboard("parameters/IntakeInSpeed", 64.0);
    int changed = prodFig.pollTuning();
    check(changed == 3, "Expected 3 tuned changes polled, got " + changed);
    check(prodFig.isModified(), "Expected isModified() == true after tuning poll");

    // Both button preset (MID) and continuous distance interpolation (3.00m) must immediately
    // reflect 36.5 RPS!
    ShotRow tunedMid = prodFig.getRequiredRowByKey("range_table", ShotPreset.MID, ShotRow.class);
    check(Math.abs(tunedMid.shooterRps() - 36.5) < 1e-6, "Tuned MID shooterRps must be 36.5");
    check(Math.abs(tunedMid.hoodRot() - 3.1) < 1e-6, "Tuned MID hoodRot must be 3.1");
    ShotRow tunedInterp =
        prodFig.interpolateTable("range_table", "distanceMeters", 3.00, ShotRow.class);
    // Midpoint between 36.5 and 39.0 is 37.75 RPS
    check(
        Math.abs(tunedInterp.shooterRps() - 37.75) < 1e-6,
        "Interpolated shooterRps at 3.00m must immediately update to 37.75, got "
            + tunedInterp.shooterRps());

    Files.deleteIfExists(laptopConfigDir.resolve(FluxFig.ACTIVE_PROFILE_FILE));
    String harvestedSnapshot = Files.readString(tmpSnapshotFile, StandardCharsets.UTF_8);
    ReleaseEntry v2 =
        FluxFig.promoteSnapshotToDirectory(
            harvestedSnapshot, laptopConfigDir, "drive-team", "Tuned MID shot on floor");
    check("v2".equals(v2.version()), "Expected auto-incremented v2 release, got " + v2.version());
    check(
        v2.notes().contains("range_table[FUEL:MID].shooterRps: 35.0 -> 36.5"),
        "Expected auto-diff summary in v2 release notes: " + v2.notes());

    // Verify locked PRODUCTION reload on v2
    FluxFig v2Prod = FluxFig.loadProduction(laptopConfigDir, "FUEL");
    check(!v2Prod.isModified(), "Promoted v2 must be unmodified");
    check(
        ("v2 (" + v2.configSha256() + ")").equals(v2Prod.getEffectiveVersion()),
        "Effective version must be v2 (" + v2.configSha256() + ")");
    check(
        Math.abs(
                v2Prod
                        .getRequiredRowByKey("range_table", ShotPreset.MID, ShotRow.class)
                        .shooterRps()
                    - 36.5)
            < 1e-6,
        "Persisted v2 MID shooterRps must be 36.5");
    check(
        Math.abs(v2Prod.getDouble("IntakeInSpeed") - 64.0) < 1e-6,
        "Persisted v2 IntakeInSpeed must be 64.0");

    // and blocks any subsequent setOverride / setTableCellOverride calls while locked in PRODUCTION
    v2Prod.enableTuning(dashboard);
    v2Prod.setOverride("IntakeInSpeed", 99.0);
    check(v2Prod.getMode() == Mode.TUNING && v2Prod.isModified(), "Pre-FMS tuning active");
    v2Prod.lockProductionOnFms(true);
    check(
        v2Prod.getMode() == Mode.PRODUCTION && !v2Prod.isModified(),
        "lockProductionOnFms(true) must force Mode.PRODUCTION and discard overrides");
    check(
        Math.abs(v2Prod.getDouble("IntakeInSpeed") - 64.0) < 1e-6,
        "FMS lock must restore committed v2 value 64.0");
    boolean blockedParamOverride = false;
    try {
      v2Prod.setOverride("IntakeInSpeed", 88.0);
    } catch (IllegalStateException expected) {
      blockedParamOverride = true;
    }
    check(blockedParamOverride, "Locked Mode.PRODUCTION must reject setOverride");
    boolean blockedCellOverride = false;
    try {
      v2Prod.setTableCellOverride("range_table", "MID", "shooterRps", 42.0);
    } catch (IllegalStateException expected) {
      blockedCellOverride = true;
    }
    check(blockedCellOverride, "Locked Mode.PRODUCTION must reject setTableCellOverride");

    // Verify that while FMS lock is active, active-profile.txt with mode=TUNING or
    // setMode(Mode.TUNING)
    // cannot unlock PRODUCTION mode until lockProductionOnFms(false) is called
    Files.writeString(
        laptopConfigDir.resolve(FluxFig.ACTIVE_PROFILE_FILE),
        FluxFig.formatActiveProfileDirective("FUEL", Mode.TUNING, v2Prod.getConfigSha256()),
        StandardCharsets.UTF_8);
    v2Prod.reload();
    check(
        v2Prod.getMode() == Mode.PRODUCTION,
        "FMS-locked instance must stay in Mode.PRODUCTION even if active-profile.txt requests"
            + " TUNING");
    v2Prod.setMode(Mode.TUNING);
    check(
        v2Prod.getMode() == Mode.PRODUCTION,
        "FMS-locked instance must ignore setMode(Mode.TUNING)");
    v2Prod.lockProductionOnFms(false);

    v2Prod.enableTuning(dashboard);
    v2Prod.setTableCellOverride("range_table", "MID", "shooterRps", "36.5rps_typo");
    List<String> customTableErrors = v2Prod.validateStrict();
    check(
        customTableErrors.stream()
            .anyMatch(e ->
                e.contains(
                    "range_table.csv [row 2, col 'shooterRps']: invalid number '36.5rps_typo'")),
        "validateStrict() must catch invalid numeric cell in custom season table range_table.csv: "
            + customTableErrors);
    String corruptSnapshot = v2Prod.getEffectiveSnapshot();
    v2Prod.clearOverrides();
    boolean promoteRejected = false;
    try {
      FluxFig.promoteSnapshotToDirectory(
          corruptSnapshot, laptopConfigDir, "drive-team", "Should fail on corrupt cell");
    } catch (IllegalStateException expected) {
      promoteRejected = true;
    }
    check(
        promoteRejected,
        "promoteSnapshotToDirectory must reject snapshot with invalid numeric cell in custom"
            + " table");
  }

  private static void testResolvedCanBusCollisionValidationHierarchicalTableOverrideAndBatterySave()
      throws Exception {
    Path tmpDir = createTempDir("fluxfig-test-crossbus");
    // On COMP_2027 (SystemCore), mechCanBus=can_s2 and auxCanBus=can_s4 (separate buses).
    // On COMP_2027:bad_fallback, both mechCanBus and auxCanBus are mistakenly mapped to "rio",
    // causing Elevator (ID 10 on can_s2) and Climber (ID 10 on can_s4) to collide on "rio"!
    Files.writeString(
        tmpDir.resolve("parameters.csv"),
        """
        key,DEFAULT,COMP_2027,COMP_2027:bad_fallback
        controllerProfile,SYSTEMCORE_2027,SYSTEMCORE_2027,ROBORIO_CANIVORE_2026
        mechCanBus,can_s2,can_s2,rio
        auxCanBus,can_s4,can_s4,rio
        """,
        StandardCharsets.UTF_8);
    Files.writeString(
        tmpDir.resolve("mechanisms.csv"),
        """
        robot,mechanism,motorId,canBus,statorLimitAmps,supplyLimitAmps,slipCurrentAmps,gravityType,kP,kI,kD,kS,kV,kA,kG,minPosRot,maxPosRot
        COMP_2027,Elevator,10,can_s2,60.0,40.0,60.0,ELEVATOR_STATIC,2.4,0,0,0,0,0,0.38,0,45
        COMP_2027,Climber,10,can_s4,60.0,40.0,60.0,NONE,1.5,0,0,0,0,0,0,0,30
        """,
        StandardCharsets.UTF_8);
    Files.writeString(
        tmpDir.resolve("elevator_presets.csv"),
        """
        robot,presetName,carriageMeters,armAngleDeg
        DEFAULT,L1,0.15,10.0
        DEFAULT,L4,1.20,-25.0
        COMP_2027,L4,1.28,-30.0
        """,
        StandardCharsets.UTF_8);
    Files.writeString(
        tmpDir.resolve("batteries.csv"),
        """
        # Fleet batteries
        batteryName,qrCode,purchaseYear,nominalRintMilliOhms,maxAllowedRintMilliOhms
        2026-B01,FLUX-BAT-01,2026,15.2,22.0
        """,
        StandardCharsets.UTF_8);

    FluxFig fig = FluxFig.load(tmpDir, "COMP_2027");
    List<String> errors = fig.validateStrict();
    check(
        errors.stream()
            .anyMatch(e ->
                e.contains(
                    "Duplicate resolved CAN ID under profile COMP_2027:bad_fallback after CAN bus"
                        + " remapping: COMP_2027:bad_fallback|rio|10")),
        "validateStrict() must catch cross-profile CAN ID collision after bus remapping: "
            + errors);

    // Fix the fallback bus in parameters.csv so Mech and rio are distinct
    Files.writeString(
        tmpDir.resolve("parameters.csv"),
        """
        key,DEFAULT,COMP_2027,COMP_2027:roborio_fallback
        controllerProfile,SYSTEMCORE_2027,SYSTEMCORE_2027,ROBORIO_CANIVORE_2026
        mechCanBus,can_s2,can_s2,Mech
        auxCanBus,can_s4,can_s4,rio
        """,
        StandardCharsets.UTF_8);
    check(fig.reloadIfChanged(), "reloadIfChanged() must detect updated parameters.csv");
    check(fig.validateStrict().isEmpty(), "Expected 0 errors after fixing fallback CAN bus");

    // Verify hierarchical row override in getTableForProfile: DEFAULT has L1 & L4 (1.20m),
    // COMP_2027 overrides L4 (1.28m) -> result must have 2 rows (L1=0.15m, L4=1.28m), NOT 3!
    List<ElevatorPreset> presets =
        fig.bindTable("elevator_presets", "COMP_2027", ElevatorPreset.class);
    check(
        presets.size() == 2,
        "Hierarchical table override must merge by RowKey (expected 2 rows, got "
            + presets.size()
            + ")");
    ElevatorPreset l4 = fig.getRequiredRowByKey("elevator_presets", "L4", ElevatorPreset.class);
    check(
        Math.abs(l4.carriageMeters() - 1.28) < 1e-6,
        "COMP_2027 L4 override must win over DEFAULT L4 (expected 1.28, got "
            + l4.carriageMeters()
            + ")");

    // Verify saveBatterySpecs updates R_int while preserving # comments
    fig.saveBatterySpecs(
        List.of(
            new BatterySpec("2026-B01", "FLUX-BAT-01", 2026, 16.8, 22.0),
            new BatterySpec("2026-B02", "FLUX-BAT-02", 2026, 14.5, 22.0)));
    check(fig.getBatteries().size() == 2, "Expected 2 batteries after saveBatterySpecs");
    check(
        Math.abs(fig.getBatteries().get("2026-B01").nominalRintMilliOhms() - 16.8) < 1e-6,
        "Updated R_int 16.8 mOhm");
    check(
        Files.readString(tmpDir.resolve("batteries.csv"), StandardCharsets.UTF_8)
            .contains("# Fleet batteries"),
        "saveBatterySpecs must preserve leading # comments");

    // Verify ActiveProfileDirective parser
    ActiveProfileDirective dir =
        FluxFig.parseActiveProfileDirective(
            FluxFig.formatActiveProfileDirective("COMP_2027", Mode.TUNING, fig.getConfigSha256()));
    check("COMP_2027".equals(dir.profile()), "Directive profile");
    check(dir.mode() == Mode.TUNING, "Directive mode TUNING");

    // Verify normalized parameter key lookup (snake_case & PascalCase -> canonical camelCase key)
    check(
        "SYSTEMCORE_2027".equals(fig.getString("ControllerProfile")),
        "Normalized PascalCase parameter lookup");
    check(
        "SYSTEMCORE_2027".equals(fig.getString("controller_profile")),
        "Normalized snake_case parameter lookup");
    check(
        "can_s2".equals(fig.getString("mech_can_bus")),
        "Normalized snake_case mech_can_bus lookup");
  }

  private static void testSharedFluxSystemSnapshotAndFluxWpiLogCodec() throws Exception {
    FluxSystemSnapshot baseline = FluxSystemSnapshot.healthySystemCoreBaseline();
    FluxSystemSnapshot reparsed = FluxSystemSnapshot.parse(baseline.serialize());
    check(reparsed.evaluate().isEmpty(), "Healthy SystemCore snapshot must have 0 warnings");

    Path logFile = createTempFile("fluxfig-wpilog-", ".wpilog");
    try (FluxWpiLogCodec.Writer writer = new FluxWpiLogCodec.Writer(logFile, "FLUX-SHARED")) {
      writer.registerStandardGeometrySchemas(0L);
      int dId = writer.startEntry("/Drive/SpeedMps", "double", "", 0L);
      int arrId = writer.startEntry("/Drive/ModuleCurrents", "double[]", "", 0L);
      int bId = writer.startEntry("/DS/Enabled", "boolean", "", 0L);
      int sId = writer.startEntry("/FluxFig/Version", "string", "", 0L);
      int pId = writer.startEntry("/Odometry/Robot", "struct:Pose2d", "", 0L);
      int t3dId = writer.startEntry("/FuelSim/Fuels", "struct:Translation3d[]", "", 0L);
      writer.appendDouble(dId, 20_000L, 4.25);
      writer.appendDoubleArray(arrId, 20_000L, new double[] {38.0, 39.5, 40.0, 38.5});
      writer.appendBoolean(bId, 20_000L, true);
      writer.appendString(sId, 20_000L, "v1");
      writer.appendPose2d(pId, 20_000L, 1.5, 2.5, 0.5);
      writer.appendTranslation3dArray(t3dId, 20_000L, new double[] {1.2, 2.4, 0.3, 4.5, 5.6, 0.9});
    }

    FluxWpiLogCodec.ParsedLog parsed = FluxWpiLogCodec.read(logFile);
    check("FLUX-SHARED".equals(parsed.extraHeader()), "Expected FLUX-SHARED header");
    check(
        Math.abs(parsed.getDoubleSeries("/Drive/SpeedMps").get(0).value() - 4.25) < 1e-6,
        "Expected /Drive/SpeedMps=4.25");
    check(
        parsed.getDoubleArraySeries("/Drive/ModuleCurrents").get(0).values().length == 4,
        "Expected 4-element double[] series");
    check(
        Math.abs(parsed.getDoubleSeries("/Drive/ModuleCurrents[1]").get(0).value() - 39.5) < 1e-6,
        "Expected indexed /Drive/ModuleCurrents[1]=39.5");
    check(parsed.getBooleanSeries("/DS/Enabled").get(0).value(), "Expected /DS/Enabled=true");
    check("v1".equals(parsed.getStringSeries("/FluxFig/Version").get(0).value()), "Expected v1");
    check(
        Math.abs(parsed.getDoubleSeries("/Odometry/Robot.x").get(0).value() - 1.5) < 1e-6,
        "Expected Pose2d .x=1.5");
    check(
        Math.abs(parsed.getDoubleSeries("/FuelSim/Fuels.count").get(0).value() - 2.0) < 1e-6,
        "Expected struct:Translation3d[] .count=2.0");
    check(
        parsed.getDoubleArraySeries("/FuelSim/Fuels").get(0).values().length == 6
            && Math.abs(parsed.getDoubleArraySeries("/FuelSim/Fuels").get(0).values()[4] - 5.6)
                < 1e-6,
        "Expected struct:Translation3d[] 6 unpacked 3D coordinates");

    // Verify FileChannel.read does not hold memory-mapped file locks blocking immediate deletion.
    Files.delete(logFile);
    check(!Files.exists(logFile), "Temp .wpilog must be immediately deletable after read()");

    // Verify absent FluxSystemSnapshot metrics return NaN / NOT MEASURED instead of fake defaults.
    check(
        !FluxSystemSnapshot.REMOTE_CAPTURE_SH_COMMAND.contains("df -BM"),
        "REMOTE_CAPTURE_SH_COMMAND must be BusyBox-safe (no GNU df -BM)");
    FluxSystemSnapshot emptySnap = FluxSystemSnapshot.parse("");
    check("UNKNOWN".equals(emptySnap.controllerType()), "Empty controllerType must be UNKNOWN");
    check("NOT MEASURED".equals(emptySnap.hostname()), "Empty hostname must be NOT MEASURED");
    check(Double.isNaN(emptySnap.cpuTempC()), "Absent cpuTempC must be NaN");
    check(Double.isNaN(emptySnap.totalCpuPct()), "Absent totalCpuPct must be NaN");
    check(Double.isNaN(emptySnap.freeStorageMb()), "Absent freeStorageMb must be NaN");
    check(emptySnap.throttledFlags() == -1, "Absent throttledFlags must be -1");
    check(
        emptySnap.evaluate().isEmpty(),
        "Empty snapshot must not trigger fabricated alerts: " + emptySnap.evaluate());
    check(
        "NOT MEASURED".equals(FluxSystemSnapshot.formatMetric(emptySnap.cpuTempC(), "%.1f", " C")),
        "formatMetric must render NaN as NOT MEASURED");

    // Verify roboRIO snapshot omits ZGC advice on GC loop spikes and preserves real low storage.
    FluxSystemSnapshot rioSnap =
        FluxSystemSnapshot.parse(
            """
            [PLATFORM]
            controllerType=ROBORIO
            hostname=roboRIO-10413-FRC
            [CPU_AND_IRQ]
            totalCpuPct=34.5
            [JVM_AND_STORAGE]
            gcCorrelatedLoopSpikes=2
            freeStorageMb=120.0
            """);
    check(Double.isNaN(rioSnap.cpuTempC()), "Unmeasured roboRIO cpuTempC stays NaN");
    check(
        !rioSnap.serialize().contains("cpuTempC="), "serialize() must omit unmeasured NaN fields");
    List<FluxSystemSnapshot.WatchDecision> rioDecisions = rioSnap.evaluate();
    check(rioDecisions.size() == 2, "Expected GC + storage alerts on roboRIO, got " + rioDecisions);
    FluxSystemSnapshot.WatchDecision gcDecision =
        rioDecisions.stream()
            .filter(d -> d.metricName().contains("GC Pause"))
            .findFirst()
            .orElseThrow();
    check(
        !gcDecision.actionableDecision().contains("UseZGC")
            && gcDecision.actionableDecision().contains("UseSerialGC"),
        "roboRIO GC advice must never recommend 64-bit ZGC: " + gcDecision.actionableDecision());
  }

  private static void testWpiLogLongUptimeAndShortBufferGuards() throws Exception {
    Path logFile = createTempFile("fluxfig-wpilog-long-uptime-", ".wpilog");
    long ts1 = 150_000_000_000L;
    long ts2 = 150_002_500_000L;
    try (FluxWpiLogCodec.Writer writer = new FluxWpiLogCodec.Writer(logFile, "LONG-UPTIME")) {
      int loopId = writer.startEntry("/Performance/TotalLoopMs", "double", "", ts1);
      int enabledId = writer.startEntry("/DriverStation/Enabled", "boolean", "", ts1);
      writer.appendDouble(loopId, ts1, 8.25);
      writer.appendDouble(loopId, ts2, 12.75);
      writer.appendBoolean(enabledId, ts1, true);
    }

    FluxWpiLogCodec.ParsedLog parsed = FluxWpiLogCodec.read(logFile);
    check(
        parsed.getDoubleSeries("/Performance/TotalLoopMs").size() == 2,
        "Samples beyond 27.77 h uptime (150e9 us) must not be dropped");
    check(
        parsed.minTimestampUs() == ts1 && parsed.maxTimestampUs() == ts2,
        "Expected exact min/max timestamps at 150e9 us, got "
            + parsed.minTimestampUs()
            + ".."
            + parsed.maxTimestampUs());
    check(
        Math.abs(parsed.durationSeconds() - 2.5) < 1e-6,
        "Expected 2.5 s duration, got " + parsed.durationSeconds());
    check(
        parsed.getBooleanSeries("/DriverStation/Enabled").size() == 1
            && parsed.getBooleanSeries("/DriverStation/Enabled").get(0).value(),
        "Boolean sample at 150e9 us must be retained");

    for (byte[] shortBytes : new byte[][] {new byte[0], new byte[6], new byte[11]}) {
      boolean threwIo = false;
      try {
        FluxWpiLogCodec.parseBuffer(Path.of("short.wpilog"), ByteBuffer.wrap(shortBytes));
      } catch (IOException expected) {
        threwIo = true;
      }
      check(
          threwIo,
          "parseBuffer() must throw IOException (not BufferUnderflowException) for "
              + shortBytes.length
              + "-byte buffer");
    }
    boolean nullThrewIo = false;
    try {
      FluxWpiLogCodec.parseBuffer(Path.of("null.wpilog"), null);
    } catch (IOException expected) {
      nullThrewIo = true;
    }
    check(nullThrewIo, "parseBuffer() must throw IOException for null buffer");
  }

  private static void testRoboRio2SnapshotCaptureParsingAndEvaluation() throws Exception {
    String cmd = FluxSystemSnapshot.REMOTE_CAPTURE_SH_COMMAND;
    check(
        cmd.contains("s1=") && cmd.contains("s2=") && cmd.contains("sleep 0.2"),
        "REMOTE_CAPTURE_SH_COMMAND must take a delta /proc/stat CPU sample");
    check(
        cmd.contains("top -b -n 1"),
        "REMOTE_CAPTURE_SH_COMMAND must provide BusyBox top fallback when ps -eo is unavailable");
    check(
        cmd.contains("internalFreeStorageMb") && cmd.contains("usbFreeStorageMb"),
        "REMOTE_CAPTURE_SH_COMMAND must report /home/lvuser internal flash and /U/logs USB"
            + " separately");
    check(
        cmd.contains("re-started"),
        "REMOTE_CAPTURE_SH_COMMAND must parse iproute2 're-started' header");

    // Verify the exact iproute2 're-started' ($1) awk parser on realistic SocketCAN output.
    String sampleIpLinkOutput =
        "3: can0: <NOARP,UP,LOWER_UP,ECHO> mtu 16 qdisc pfifo_fast state UP mode DEFAULT qlen 10\n"
            + "    link/can  promiscuity 0 minmtu 0 maxmtu 0\n"
            + "    can state ERROR-ACTIVE (berr-counter tx 0 rx 0) restart-ms 0\n"
            + "    re-started bus-errors arbit-lost error-warn error-pass bus-off\n"
            + "    3          5          0          1          0          0\n";
    Process proc =
        new ProcessBuilder(
                "sh",
                "-c",
                "awk '/re-started|restarts/ {col=1; for(i=1;i<=NF;i++) if($i ~ /^re-?start/)"
                    + " {col=i; break} if(getline>0) print $(col)+0; exit}'")
            .start();
    try (OutputStream os = proc.getOutputStream()) {
      os.write(sampleIpLinkOutput.getBytes(StandardCharsets.UTF_8));
    }
    String rstOut = new String(proc.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
    check(proc.waitFor() == 0 && "3".equals(rstOut), "Expected re-started=3, got '" + rstOut + "'");

    // RoboRIO 2.0 snapshot with TotalLoopMs overrun, PhoenixSignalsMs spike, /home/lvuser low flash
    // (hidden behind large USB stick before fix), and CAN re-started=2.
    FluxSystemSnapshot rioOverrunSnap =
        FluxSystemSnapshot.parse(
            """
            [PLATFORM]
            controllerType=ROBORIO
            hostname=roboRIO-10413-FRC
            [LOOP_AND_TIMING]
            loopPeriodMs=20.0
            loopMedianMs=7.80
            loopP99Ms=23.50
            loopMaxMs=31.20
            phoenixSignalsTraceMaxMs=8.40
            commandSchedulerTraceMaxMs=6.10
            robotContainerTraceMaxMs=1.90
            [CPU_AND_IRQ]
            totalCpuPct=52.0
            javaProcessCpuPct=38.0
            [SOCKETCAN]
            can.can0=42000,18000,0,0,0,0,2,ERROR-ACTIVE
            [STORAGE]
            internalFreeStorageMb=110.0
            usbFreeStorageMb=14800.0
            freeStorageMb=110.0
            """);
    check(rioOverrunSnap.isRoboRio(), "Snapshot must identify as roboRIO");
    check(
        rioOverrunSnap.applicableMetricCount() == 8,
        "roboRIO applicable metric count must reflect roboRIO hardware (8), got "
            + rioOverrunSnap.applicableMetricCount());
    check(
        Math.abs(rioOverrunSnap.internalFreeStorageMb() - 110.0) < 1e-6
            && Math.abs(rioOverrunSnap.usbFreeStorageMb() - 14800.0) < 1e-6,
        "Internal and USB storage must both round-trip");
    FluxSystemSnapshot rioRoundTrip = FluxSystemSnapshot.parse(rioOverrunSnap.serialize());
    List<FluxSystemSnapshot.WatchDecision> rioDecisions = rioRoundTrip.evaluate();
    check(
        rioDecisions.stream().anyMatch(d -> d.metricName().contains("Loop Period Jitter")),
        "TotalLoopMs p99=23.5ms on 20ms roboRIO must trigger loop jitter decision: "
            + rioDecisions);
    check(
        rioDecisions.stream().anyMatch(d -> d.metricName().contains("PhoenixSignalsMs")),
        "PhoenixSignalsMs=8.4ms on 20ms roboRIO must trigger subsystem breakdown: " + rioDecisions);
    check(
        rioDecisions.stream()
            .anyMatch(d ->
                d.category().contains("Storage")
                    && "CRITICAL".equals(d.severity())
                    && d.measuredValue().contains("Internal=110 MB")
                    && d.measuredValue().contains("USB=14800 MB")),
        "Low /home/lvuser flash (110 MB) must trigger CRITICAL even with 14.8 GB USB: "
            + rioDecisions);
    check(
        rioDecisions.stream()
            .anyMatch(d ->
                d.metricName().contains("CAN Error State")
                    && "CRITICAL".equals(d.severity())
                    && d.measuredValue().contains("restarts=2")),
        "CAN re-started=2 must trigger CRITICAL CAN alert: " + rioDecisions);
    check(
        "CRITICAL".equals(rioRoundTrip.verdictSummary(rioDecisions)),
        "Expected CRITICAL verdictSummary");

    // Verify single-loop TotalLoopMs max overrun fires even when p99 is within 20 ms budget.
    FluxSystemSnapshot rioPeakOnly =
        FluxSystemSnapshot.parse(
            """
            [PLATFORM]
            controllerType=ROBORIO
            [LOOP_AND_TIMING]
            loopPeriodMs=20.0
            loopMedianMs=6.50
            loopP99Ms=14.00
            loopMaxMs=29.00
            """);
    List<FluxSystemSnapshot.WatchDecision> peakDecisions = rioPeakOnly.evaluate();
    check(
        peakDecisions.stream().anyMatch(d -> d.metricName().contains("Control Loop Overrun")),
        "Single-loop TotalLoopMs=29ms overrun on 20ms roboRIO must fire alert: " + peakDecisions);

    // Honest NO DATA verdict on completely unmeasured snapshot (never false NOMINAL).
    FluxSystemSnapshot emptySnap = FluxSystemSnapshot.parse("[PLATFORM]\ncontrollerType=ROBORIO\n");
    check(
        "NO DATA".equals(emptySnap.verdictSummary(emptySnap.evaluate())),
        "Unmeasured roboRIO snapshot must return NO DATA verdict, got "
            + emptySnap.verdictSummary(emptySnap.evaluate()));
  }

  private static void testHardwareSafetyValidatorBypassesClosed() throws Exception {
    // Baseline valid multi-robot config matching FUEL + COMP_2027 (including SwerveDriveFL row).
    Map<String, String> validBase = new LinkedHashMap<>();
    validBase.put(
        "parameters.csv",
        """
        key,DEFAULT,COMP_2027,FUEL
        controllerProfile,ROBORIO_CANIVORE_2026,SYSTEMCORE_2027,ROBORIO_CANIVORE_2026
        loopPeriodMs,20,5,20
        swerveCanBus,Drivetrain,can_s0,Drivetrain
        mechCanBus,Mech,can_s2,Mech
        auxCanBus,rio,can_s4,rio
        simulateMissingMechanisms,false,false,false
        maxLinearSpeedMps,4.5,4.8,4.5
        maxAngularSpeedRadPerSec,4.71,10.5,4.71
        driveStatorLimitAmps,60.0,60.0,60.0
        driveSupplyLimitAmps,40.0,40.0,40.0
        driveSlipCurrentAmps,60.0,60.0,60.0
        pigeonId,20,20,20
        trackWidthMeters,0.56515,0.56515,0.56515
        wheelBaseMeters,0.56515,0.56515,0.56515
        wheelRadiusMeters,0.0508,0.0508,0.0508
        driveGearRatio,6.3947,6.3947,6.3947
        turnGearRatio,12.1,12.1,12.1
        """);
    validBase.put(
        "mechanisms.csv",
        """
        robot,mechanism,motorId,canBus,statorLimitAmps,supplyLimitAmps,slipCurrentAmps,gravityType,kP,kI,kD,kS,kV,kA,kG,minPosRot,maxPosRot,followerMotorId,invertFollower,motorInverted,gearRatio
        FUEL,SwerveDriveFL,1,Drivetrain,60.0,40.0,60.0,NONE,0.90,0.0,0.0,0.14,0.79,0.10,0.0,-10000.0,10000.0,-1,false,false,6.3947
        FUEL,Shooter,11,$mechCanBus,60.0,40.0,60.0,NONE,0.35,0.0,0.0,0.20,0.118,0.018,0.0,-10000.0,10000.0,10,true,true,1.0
        FUEL,Hood,12,Mech,40.0,25.0,40.0,NONE,2.80,0.0,0.05,0.16,0.150,0.010,0.0,0.0,12.5,-1,false,false,1.0
        """);
    validBase.put(
        "swerve_modules.csv",
        """
        robot,corner,driveMotorId,turnMotorId,cancoderId,encoderOffsetRot,invertDrive,invertTurn
        FUEL,FL,2,1,21,0.1052,false,false
        FUEL,FR,4,3,22,-0.1206,true,false
        FUEL,BL,6,5,23,-0.4667,false,false
        FUEL,BR,8,7,24,-0.0371,true,false
        """);
    validBase.put(
        "range_table.csv",
        """
        distanceMeters,shooterRps,hoodRotations,timeOfFlightSec
        1.22,33.33,0.00,0.22
        2.84,36.67,3.90,0.40
        4.67,40.00,8.85,0.62
        """);
    FluxFig baseFig = FluxFig.fromCsvMap(validBase, "FUEL");
    List<String> baseErrors = baseFig.validateStrict();
    check(
        baseErrors.isEmpty(), "Valid multi-table baseline must pass validateStrict: " + baseErrors);

    // Bypass (1): NaN / Infinity in numeric PID/FF gains and parameters.
    Map<String, String> nanMechs = new LinkedHashMap<>(validBase);
    nanMechs.put(
        "mechanisms.csv",
        validBase.get("mechanisms.csv").replace("0.35,0.0,0.0", "NaN,0.0,Infinity"));
    List<String> nanErrors = FluxFig.fromCsvMap(nanMechs, "FUEL").validateStrict();
    check(
        nanErrors.stream().anyMatch(e -> e.contains("non-finite")),
        "validateStrict() must reject NaN/Infinity in mechanism PID/FF gains: " + nanErrors);

    Map<String, String> nanParam = new LinkedHashMap<>(validBase);
    nanParam.put(
        "parameters.csv", validBase.get("parameters.csv").replace("4.5,4.8,4.5", "4.5,NaN,4.5"));
    FluxFig nanParamFig = FluxFig.fromCsvMap(nanParam, "COMP_2027");
    check(
        nanParamFig.validateStrict().stream().anyMatch(e -> e.contains("non-finite")),
        "validateStrict() must reject NaN in parameters.csv");
    boolean getDoubleRejectedNaN = false;
    try {
      nanParamFig.getDouble("maxLinearSpeedMps");
    } catch (IllegalArgumentException expected) {
      getDoubleRejectedNaN = true;
    }
    check(getDoubleRejectedNaN, "getDouble() must reject NaN");

    // Bypass (2): Invalid boolean typos (motorInverted=ture, invertFollower=1,
    // simulateMissingMechanisms=ture).
    Map<String, String> badBoolMechs = new LinkedHashMap<>(validBase);
    badBoolMechs.put(
        "mechanisms.csv", validBase.get("mechanisms.csv").replace("10,true,true", "10,1,ture"));
    List<String> badBoolMechErrors = FluxFig.fromCsvMap(badBoolMechs, "FUEL").validateStrict();
    check(
        badBoolMechErrors.stream().anyMatch(e -> e.contains("invalid boolean")),
        "validateStrict() must reject invalid boolean typos in mechanisms.csv: "
            + badBoolMechErrors);

    Map<String, String> badBoolParams = new LinkedHashMap<>(validBase);
    badBoolParams.put(
        "parameters.csv",
        validBase.get("parameters.csv").replace("false,false,false", "false,false,ture"));
    FluxFig badBoolParamFig = FluxFig.fromCsvMap(badBoolParams, "FUEL");
    check(
        badBoolParamFig.validateStrict().stream().anyMatch(e -> e.contains("invalid boolean")),
        "validateStrict() must reject invalid boolean typo in parameters.csv");
    boolean getBoolRejectedTypo = false;
    try {
      badBoolParamFig.getBoolean("simulateMissingMechanisms");
    } catch (IllegalArgumentException expected) {
      getBoolRejectedTypo = true;
    }
    check(
        getBoolRejectedTypo, "getBoolean() must reject 'ture' instead of silently returning false");

    // Bypass (3): $mechCanBus vs literal "Mech" CAN ID collision (both row orders).
    Map<String, String> refThenLiteral = new LinkedHashMap<>(validBase);
    refThenLiteral.put(
        "mechanisms.csv",
        """
        robot,mechanism,motorId,canBus,statorLimitAmps,supplyLimitAmps,slipCurrentAmps,gravityType,kP,kI,kD,kS,kV,kA,kG,minPosRot,maxPosRot,followerMotorId,invertFollower,motorInverted,gearRatio
        FUEL,Shooter,11,$mechCanBus,60.0,40.0,60.0,NONE,0.35,0.0,0.0,0.20,0.118,0.018,0.0,-10000.0,10000.0,-1,false,false,1.0
        FUEL,Hood,11,Mech,40.0,25.0,40.0,NONE,2.80,0.0,0.05,0.16,0.150,0.010,0.0,0.0,12.5,-1,false,false,1.0
        """);
    List<String> refLitErrors = FluxFig.fromCsvMap(refThenLiteral, "FUEL").validateStrict();
    check(
        refLitErrors.stream()
            .anyMatch(e -> e.contains("Duplicate resolved CAN ID") && e.contains("FUEL|Mech|11")),
        "validateStrict() must catch $mechCanBus vs literal 'Mech' CAN ID collision: "
            + refLitErrors);

    Map<String, String> literalThenRef = new LinkedHashMap<>(validBase);
    literalThenRef.put(
        "mechanisms.csv",
        """
        robot,mechanism,motorId,canBus,statorLimitAmps,supplyLimitAmps,slipCurrentAmps,gravityType,kP,kI,kD,kS,kV,kA,kG,minPosRot,maxPosRot,followerMotorId,invertFollower,motorInverted,gearRatio
        FUEL,Hood,11,Mech,40.0,25.0,40.0,NONE,2.80,0.0,0.05,0.16,0.150,0.010,0.0,0.0,12.5,-1,false,false,1.0
        FUEL,Shooter,11,$mechCanBus,60.0,40.0,60.0,NONE,0.35,0.0,0.0,0.20,0.118,0.018,0.0,-10000.0,10000.0,-1,false,false,1.0
        """);
    List<String> litRefErrors = FluxFig.fromCsvMap(literalThenRef, "FUEL").validateStrict();
    check(
        litRefErrors.stream()
            .anyMatch(e -> e.contains("Duplicate resolved CAN ID") && e.contains("FUEL|Mech|11")),
        "validateStrict() must catch literal 'Mech' vs $mechCanBus CAN ID collision regardless of"
            + " order: "
            + litRefErrors);

    // Bypass (4a): swerve_modules.csv invalid corners, CAN ID collisions, pigeonId collision, and
    // cross-table collision against mechanisms.csv.
    Map<String, String> badSwerve = new LinkedHashMap<>(validBase);
    badSwerve.put(
        "mechanisms.csv",
        validBase.get("mechanisms.csv")
            + "FUEL,RogueClimber,4,Drivetrain,50.0,35.0,50.0,NONE,1.0,0,0,0,0,0,0,0,10,-1,false,false,1.0\n");
    badSwerve.put(
        "swerve_modules.csv",
        """
        robot,corner,driveMotorId,turnMotorId,cancoderId,encoderOffsetRot,invertDrive,invertTurn
        FUEL,FL,2,1,20,0.1052,false,yes
        FUEL,FR,4,3,65,-0.1206,true,false
        FUEL,XX,2,5,23,-0.4667,false,false
        FUEL,BR,8,7,24,-0.0371,true,false
        """);
    List<String> swerveErrors = FluxFig.fromCsvMap(badSwerve, "FUEL").validateStrict();
    check(
        swerveErrors.stream().anyMatch(e -> e.contains("invalid corner 'XX'")),
        "Expected invalid swerve corner error: " + swerveErrors);
    check(
        swerveErrors.stream().anyMatch(e -> e.contains("missing required swerve corner 'BL'")),
        "Expected missing swerve corner BL error: " + swerveErrors);
    check(
        swerveErrors.stream().anyMatch(e -> e.contains("cancoderId must be in [0, 62]")),
        "Expected out-of-range cancoderId error: " + swerveErrors);
    check(
        swerveErrors.stream().anyMatch(e -> e.contains("collides with pigeonId=20")),
        "Expected swerve CAN ID vs pigeonId collision error: " + swerveErrors);
    check(
        swerveErrors.stream().anyMatch(e -> e.contains("Cross-table CAN ID collision")),
        "Expected cross-table mechanisms.csv vs swerve_modules.csv collision error: "
            + swerveErrors);
    check(
        swerveErrors.stream().anyMatch(e -> e.contains("invalid boolean 'yes'")),
        "Expected strict boolean check on swerve_modules.csv invertTurn: " + swerveErrors);

    // Bypass (4b): range_table.csv non-monotonic distances and unsafe shooterRps > 45.0.
    Map<String, String> badRange = new LinkedHashMap<>(validBase);
    badRange.put(
        "range_table.csv",
        """
        distanceMeters,shooterRps,hoodRotations,timeOfFlightSec
        2.50,35.0,2.0,0.30
        2.00,60.0,-0.5,0.40
        """);
    List<String> rangeErrors = FluxFig.fromCsvMap(badRange, "FUEL").validateStrict();
    check(
        rangeErrors.stream().anyMatch(e -> e.contains("strictly increasing")),
        "validateStrict() must reject non-monotonic range_table.csv distances: " + rangeErrors);
    check(
        rangeErrors.stream().anyMatch(e -> e.contains("shooterRps") && e.contains("45.0")),
        "validateStrict() must reject unsafe range_table.csv shooterRps > 45.0: " + rangeErrors);
    check(
        rangeErrors.stream().anyMatch(e -> e.contains("hoodRotations")),
        "validateStrict() must reject negative range_table.csv hoodRotations: " + rangeErrors);

    // Bypass (5): Invalid physical constants in parameters.csv and unresolved $typoCanBus.
    Map<String, String> badPhysicalAndRef = new LinkedHashMap<>(validBase);
    badPhysicalAndRef.put(
        "parameters.csv",
        validBase
            .get("parameters.csv")
            .replace("loopPeriodMs,20,5,20", "loopPeriodMs,20,5,0")
            .replace("driveGearRatio,6.3947,6.3947,6.3947", "driveGearRatio,6.3947,-1.0,6.3947")
            .replace(
                "wheelRadiusMeters,0.0508,0.0508,0.0508", "wheelRadiusMeters,0.0,0.0508,0.0508")
            .replace("maxLinearSpeedMps,4.5,4.8,4.5", "maxLinearSpeedMps,4.5,4.8,-2.0")
            .replace("pigeonId,20,20,20", "pigeonId,20,20,70"));
    badPhysicalAndRef.put(
        "mechanisms.csv", validBase.get("mechanisms.csv").replace("$mechCanBus", "$typoCanBus"));
    List<String> physErrors = FluxFig.fromCsvMap(badPhysicalAndRef, "FUEL").validateStrict();
    check(
        physErrors.stream().anyMatch(e -> e.contains("loopPeriodMs")),
        "validateStrict() must reject loopPeriodMs <= 0: " + physErrors);
    check(
        physErrors.stream().anyMatch(e -> e.contains("driveGearRatio")),
        "validateStrict() must reject driveGearRatio <= 0: " + physErrors);
    check(
        physErrors.stream().anyMatch(e -> e.contains("wheelRadiusMeters")),
        "validateStrict() must reject wheelRadiusMeters <= 0: " + physErrors);
    check(
        physErrors.stream().anyMatch(e -> e.contains("maxLinearSpeedMps")),
        "validateStrict() must reject maxLinearSpeedMps <= 0: " + physErrors);
    check(
        physErrors.stream().anyMatch(e -> e.contains("pigeonId must be in [0, 62]")),
        "validateStrict() must reject out-of-range pigeonId: " + physErrors);
    check(
        physErrors.stream().anyMatch(e -> e.contains("Unresolved CAN bus reference '$typoCanBus'")),
        "validateStrict() must reject unresolved $typoCanBus reference: " + physErrors);
  }

  private static void testMultiConfigPresetsActiveProfileChannelAndTargetedCellTuning()
      throws Exception {
    check(
        "/tmp/fluxfig-tuned-snapshot.txt".equals(FluxFig.DEFAULT_TMP_TUNED_SNAPSHOT_REMOTE_PATH),
        "Canonical POSIX tuned snapshot remote path must use forward slashes");

    String formatted =
        FluxFig.formatActiveProfileDirective(
            "CHASSIS_3", Mode.TUNING, "aa7a7262", "EXPERIMENTAL", "01_crawl_1p5mps");
    ActiveProfileDirective parsed = FluxFig.parseActiveProfileDirective(formatted);
    check("CHASSIS_3".equals(parsed.profile()), "Parsed profile CHASSIS_3");
    check(parsed.mode() == Mode.TUNING, "Parsed mode TUNING");
    check("aa7a7262".equals(parsed.expectedConfigSha256()), "Parsed ConfigSHA256");
    check("EXPERIMENTAL".equals(parsed.channel()), "Parsed channel EXPERIMENTAL");
    check("01_crawl_1p5mps".equals(parsed.preset()), "Parsed preset name");

    ActiveProfileDirective legacyDir =
        FluxFig.parseActiveProfileDirective("FUEL\nmode=PRODUCTION\nConfigSHA256=12345678\n");
    check("STABLE".equals(legacyDir.channel()), "Legacy PRODUCTION defaults channel to STABLE");
    check("STABLE".equals(legacyDir.preset()), "Legacy PRODUCTION defaults preset to STABLE");

    String baseParams =
        """
        # Base fleet parameters
        key,DEFAULT,FUEL,CHASSIS_3
        controllerProfile,ROBORIO_CANIVORE_2026,ROBORIO_CANIVORE_2026,ROBORIO_CANIVORE_2026
        swerveCanBus,Drivetrain,Drivetrain,rio
        pigeonId,20,20,24
        maxLinearSpeedMps,4.5,,4.2
        maxAngularSpeedRadPerSec,4.71,,
        driveStatorLimitAmps,60.0,,
        driveSupplyLimitAmps,40.0,,
        driveSlipCurrentAmps,60.0,,
        joystickSensitivity,0.80,,
        """;
    String crawlPreset =
        """
        # Crawl preset for first carpet run
        key,DEFAULT
        maxLinearSpeedMps,1.5
        maxAngularSpeedRadPerSec,2.5
        joystickSensitivity,0.65
        """;
    String mergedParams =
        FluxFig.mergeBehavioralPresetParametersCsv(baseParams, crawlPreset, "CHASSIS_3");
    String baseMechs =
        """
        robot,mechanism,motorId,canBus,statorLimitAmps,supplyLimitAmps,slipCurrentAmps,gravityType,kP,kI,kD,kS,kV,kA,kG,minPosRot,maxPosRot,followerMotorId,invertFollower,motorInverted,gearRatio
        CHASSIS_3,SwerveDriveFL,1,rio,60.0,40.0,60.0,NONE,0.90,0.0,0.0,0.14,0.79,0.10,0.0,-10000.0,10000.0,-1,false,false,6.3947
        """;
    FluxFig mergedFig =
        FluxFig.fromCsvMap(
            Map.of("parameters.csv", mergedParams, "mechanisms.csv", baseMechs), "CHASSIS_3");
    check(
        mergedFig.validateStrict().isEmpty(),
        "Merged behavioral preset must pass validateStrict(): " + mergedFig.validateStrict());
    check(
        Math.abs(mergedFig.getDouble("maxLinearSpeedMps") - 1.5) < 1e-6,
        "Merged preset must override CHASSIS_3 shadowing maxLinearSpeedMps to 1.5");
    check(
        Math.abs(mergedFig.getDouble("maxAngularSpeedRadPerSec") - 2.5) < 1e-6,
        "Merged preset must update maxAngularSpeedRadPerSec to 2.5");
    check(
        Math.abs(mergedFig.getDouble("joystickSensitivity") - 0.65) < 1e-6,
        "Merged preset must update existing behavioral key joystickSensitivity");
    check(
        "rio".equals(mergedFig.getString("swerveCanBus")) && mergedFig.getInt("pigeonId") == 24,
        "Merged preset must preserve CHASSIS_3 hardware topology (swerveCanBus=rio, pigeonId=24)");
    check(
        mergedParams.contains("# Base fleet parameters"),
        "Merged parameters.csv must preserve leading comments");

    boolean rejectedHardwareKey = false;
    try {
      FluxFig.mergeBehavioralPresetParametersCsv(
          baseParams, "key,DEFAULT\nswerveCanBus,CANdace\n", "CHASSIS_3");
    } catch (IllegalArgumentException expected) {
      rejectedHardwareKey = true;
    }
    check(rejectedHardwareKey, "Behavioral preset must reject hardware topology key swerveCanBus");

    // Targeted single-cell tuning on mechanisms.csv SwerveDriveFL.kP and structural guards.
    InMemoryTuningBackend backend = new InMemoryTuningBackend();
    Path tmpSnap = createTempFile("fluxfig-targeted-snap-", ".txt");
    mergedFig.setTmpTunedSnapshotPath(tmpSnap);
    mergedFig.registerTunableParameters("maxLinearSpeedMps", "joystickSensitivity");
    mergedFig.registerTunableTableCell("mechanisms", "SwerveDriveFL", "kP");
    mergedFig.enableTuning(backend);
    check(
        "0.90"
            .equals(
                backend.getPublishedTopics().get("/FluxFig/Tuning/mechanisms/SwerveDriveFL/kP")),
        "Targeted table cell must publish SwerveDriveFL.kP");
    backend.putFromDashboard("mechanisms/SwerveDriveFL/kP", "1.15");
    backend.putFromDashboard("parameters/maxLinearSpeedMps", "2.0");
    check(mergedFig.pollTuning() == 2, "Expected 2 polled targeted tuning edits");
    check(
        Math.abs(mergedFig.getMechanismSpec("CHASSIS_3", "SwerveDriveFL").kP() - 1.15) < 1e-6,
        "Targeted cell edit must immediately update hydrated MechanismSpec kP");
    String snap = Files.readString(tmpSnap, StandardCharsets.UTF_8);
    check(
        snap.contains("mechanisms[CHASSIS_3:SwerveDriveFL].kP: 0.90 -> 1.15")
            && snap.contains("CHASSIS_3.maxLinearSpeedMps: 1.5 -> 2.0"),
        "Written tuned snapshot must capture both parameter and targeted table cell overrides: "
            + snap);

    boolean rejectedStructuralParam = false;
    try {
      mergedFig.registerTunableParameters("driveStatorLimitAmps");
    } catch (IllegalArgumentException expected) {
      rejectedStructuralParam = true;
    }
    check(rejectedStructuralParam, "registerTunableParameters must reject driveStatorLimitAmps");

    boolean rejectedStructuralCell = false;
    try {
      mergedFig.registerTunableTableCell("mechanisms", "SwerveDriveFL", "statorLimitAmps");
    } catch (IllegalArgumentException expected) {
      rejectedStructuralCell = true;
    }
    check(rejectedStructuralCell, "registerTunableTableCell must reject statorLimitAmps");
  }

  private static void testWpiLogControlFinishAndExtendedStructTypes() throws Exception {
    Path logFile = createTempFile("fluxfig-wpilog-structs-", ".wpilog");
    try (FluxWpiLogCodec.Writer writer = new FluxWpiLogCodec.Writer(logFile, "STRUCTS")) {
      writer.registerStandardGeometrySchemas(0L);
      int tempId = writer.startEntry("/Temp/Metric", "double", "", 1_000L);
      writer.appendDouble(tempId, 2_000L, 1.25);
      writer.finishEntry(tempId, 3_000L);
      writer.appendDouble(tempId, 4_000L, 99.0);

      int pose3dArrId = writer.startEntry("/Vision/TagPoses", "struct:Pose3d[]", "", 1_000L);
      int swerveArrId =
          writer.startEntry("/Drive/MeasuredStates", "struct:SwerveModuleState[]", "", 1_000L);
      int speedsId = writer.startEntry("/Drive/ChassisSpeeds", "struct:ChassisSpeeds", "", 1_000L);

      writer.appendPose3dArray(
          pose3dArrId,
          10_000L,
          new double[] {1.0, 2.0, 0.5, 1.0, 0.0, 0.0, 0.0, 3.0, 4.0, 1.2, 0.707, 0.0, 0.0, 0.707});
      writer.appendPose3dArray(pose3dArrId, 20_000L, new double[0]);
      writer.appendSwerveModuleStateArray(
          swerveArrId, 10_000L, new double[] {2.5, 0.1, 2.6, 0.2, 2.4, -0.1, 2.55, 0.0});
      writer.appendChassisSpeeds(speedsId, 10_000L, 3.1, -0.4, 1.25);
    }

    FluxWpiLogCodec.ParsedLog parsed = FluxWpiLogCodec.read(logFile);
    check(
        parsed.getDoubleSeries("/Temp/Metric").size() == 1
            && Math.abs(parsed.getDoubleSeries("/Temp/Metric").get(0).value() - 1.25) < 1e-6,
        "CONTROL_FINISH must stop attributing samples to finished entry ID");

    check(
        parsed.getDoubleSeries("/Vision/TagPoses.count").size() == 2
            && Math.abs(parsed.getDoubleSeries("/Vision/TagPoses.count").get(0).value() - 2.0)
                < 1e-6
            && Math.abs(parsed.getDoubleSeries("/Vision/TagPoses.count").get(1).value() - 0.0)
                < 1e-6,
        "Expected struct:Pose3d[] counts 2 then 0");
    check(
        parsed.getDoubleArraySeries("/Vision/TagPoses").get(0).values().length == 14
            && Math.abs(parsed.getDoubleArraySeries("/Vision/TagPoses").get(0).values()[9] - 1.2)
                < 1e-6,
        "Expected 14 unpacked Pose3d[] doubles");

    check(
        Math.abs(parsed.getDoubleSeries("/Drive/MeasuredStates.count").get(0).value() - 4.0) < 1e-6
            && Math.abs(
                    parsed.getDoubleSeries("/Drive/MeasuredStates[1].speed").get(0).value() - 2.6)
                < 1e-6
            && Math.abs(
                    parsed.getDoubleSeries("/Drive/MeasuredStates[2].angleRad").get(0).value()
                        + 0.1)
                < 1e-6,
        "Expected struct:SwerveModuleState[] indexed speed and angleRad series");

    check(
        Math.abs(parsed.getDoubleSeries("/Drive/ChassisSpeeds.vx").get(0).value() - 3.1) < 1e-6
            && Math.abs(parsed.getDoubleSeries("/Drive/ChassisSpeeds.vy").get(0).value() + 0.4)
                < 1e-6
            && Math.abs(parsed.getDoubleSeries("/Drive/ChassisSpeeds.omega").get(0).value() - 1.25)
                < 1e-6,
        "Expected struct:ChassisSpeeds vx/vy/omega series");
  }

  private static void testRequiredSwerveParametersRejectBlankEffectiveValues() throws Exception {
    String baseParams =
        """
        key,DEFAULT,FUEL,CHASSIS_3
        controllerProfile,ROBORIO_CANIVORE_2026,ROBORIO_CANIVORE_2026,ROBORIO_CANIVORE_2026
        loopPeriodMs,20,20,20
        swerveCanBus,Drivetrain,Drivetrain,Drivetrain
        mechCanBus,Mech,Mech,rio
        auxCanBus,rio,rio,rio
        maxLinearSpeedMps,4.5,,
        maxAngularSpeedRadPerSec,4.71,,
        driveStatorLimitAmps,60.0,,
        driveSupplyLimitAmps,40.0,,
        driveSlipCurrentAmps,60.0,,
        pigeonId,25,20,24
        trackWidthMeters,0.56515,0.56515,0.6812788
        wheelBaseMeters,0.56515,0.56515,0.4780788
        wheelRadiusMeters,0.0508,0.0508,0.0508
        driveGearRatio,6.394736842105262,6.394736842105262,6.394736842105262
        turnGearRatio,12.1,12.1,12.1
        """;
    String baseSwerve =
        """
        robot,corner,driveMotorId,turnMotorId,cancoderId,encoderOffsetRot,invertDrive,invertTurn
        FUEL,FL,2,1,21,0.10,false,false
        FUEL,FR,4,3,22,-0.12,true,false
        FUEL,BL,6,5,23,-0.46,false,false
        FUEL,BR,8,7,24,-0.03,true,false
        CHASSIS_3,FL,7,8,23,0.12,false,false
        CHASSIS_3,FR,1,2,20,-0.29,true,false
        CHASSIS_3,BL,5,6,22,0.02,false,false
        CHASSIS_3,BR,3,4,21,0.47,true,false
        """;
    String baseMechs =
        """
        robot,mechanism,motorId,canBus,statorLimitAmps,supplyLimitAmps,slipCurrentAmps,gravityType,kP,kI,kD,kS,kV,kA,kG,minPosRot,maxPosRot,followerMotorId,invertFollower,motorInverted,gearRatio
        FUEL,SwerveDriveFL,2,Drivetrain,60.0,40.0,60.0,NONE,0.90,0.0,0.0,0.14,0.79,0.10,0.0,-10000.0,10000.0,-1,false,false,6.3947
        CHASSIS_3,SwerveDriveFL,7,Drivetrain,60.0,40.0,60.0,NONE,0.90,0.0,0.0,0.14,0.79,0.10,0.0,-10000.0,10000.0,-1,false,false,6.3947
        """;

    FluxFig valid =
        FluxFig.fromCsvMap(
            Map.of(
                "parameters.csv",
                baseParams,
                "swerve_modules.csv",
                baseSwerve,
                "mechanisms.csv",
                baseMechs),
            "CHASSIS_3");
    check(
        valid.validateStrict().isEmpty(),
        "Baseline config with DEFAULT-inherited drive limits must pass validateStrict(): "
            + valid.validateStrict());

    String[] requiredKeys = {
      "swerveCanBus",
      "pigeonId",
      "trackWidthMeters",
      "wheelBaseMeters",
      "wheelRadiusMeters",
      "driveGearRatio",
      "turnGearRatio",
      "maxLinearSpeedMps",
      "maxAngularSpeedRadPerSec",
      "driveStatorLimitAmps",
      "driveSupplyLimitAmps",
      "driveSlipCurrentAmps"
    };
    for (String key : requiredKeys) {
      String blanked = baseParams.replaceFirst("(?m)^" + key + ",.*$", key + ",,,");
      FluxFig fig =
          FluxFig.fromCsvMap(
              Map.of(
                  "parameters.csv",
                  blanked,
                  "swerve_modules.csv",
                  baseSwerve,
                  "mechanisms.csv",
                  baseMechs),
              "CHASSIS_3");
      List<String> errs = fig.validateStrict();
      check(
          errs.stream().anyMatch(e -> e.contains(key) && e.contains("CHASSIS_3")),
          "Blanking required key "
              + key
              + " across DEFAULT and CHASSIS_3 must fail validateStrict()");

      // Blanking only the robot cell while DEFAULT stays populated must remain valid.
      String inherited = baseParams.replaceFirst("(?m)^(" + key + ",[^,]+,[^,]*),[^,]*$", "$1,");
      FluxFig inheritedFig =
          FluxFig.fromCsvMap(
              Map.of(
                  "parameters.csv",
                  inherited,
                  "swerve_modules.csv",
                  baseSwerve,
                  "mechanisms.csv",
                  baseMechs),
              "CHASSIS_3");
      check(
          inheritedFig.validateStrict().isEmpty(),
          "Blanking only CHASSIS_3 cell for "
              + key
              + " while DEFAULT has a value must inherit cleanly: "
              + inheritedFig.validateStrict());
    }

    // Deleting a required row completely while swerve_modules.csv is present must also fail.
    String removedRow = baseParams.replaceFirst("(?m)^swerveCanBus,.*\\n", "");
    FluxFig removedFig =
        FluxFig.fromCsvMap(
            Map.of(
                "parameters.csv",
                removedRow,
                "swerve_modules.csv",
                baseSwerve,
                "mechanisms.csv",
                baseMechs),
            "CHASSIS_3");
    check(
        removedFig.validateStrict().stream()
            .anyMatch(e -> e.contains("swerveCanBus") && e.contains("CHASSIS_3")),
        "Removing swerveCanBus row while swerve_modules.csv exists must fail validateStrict()");
  }

  private static void testRangeTableBlankCellsMissingSwerveDriveFlAndInvalidFieldProfile() {
    String baseParams =
        """
        key,DEFAULT,FUEL,CHASSIS_3
        controllerProfile,ROBORIO_CANIVORE_2026,ROBORIO_CANIVORE_2026,ROBORIO_CANIVORE_2026
        loopPeriodMs,20,20,20
        swerveCanBus,Drivetrain,Drivetrain,Drivetrain
        mechCanBus,Mech,Mech,rio
        auxCanBus,rio,rio,rio
        maxLinearSpeedMps,4.5,,
        maxAngularSpeedRadPerSec,4.71,,
        driveStatorLimitAmps,60.0,,
        driveSupplyLimitAmps,40.0,,
        driveSlipCurrentAmps,60.0,,
        pigeonId,25,20,24
        trackWidthMeters,0.56515,0.56515,0.6812788
        wheelBaseMeters,0.56515,0.56515,0.4780788
        wheelRadiusMeters,0.0508,0.0508,0.0508
        driveGearRatio,6.394736842105262,6.394736842105262,6.394736842105262
        turnGearRatio,12.1,12.1,12.1
        fieldProfile,FULL_FIELD,FULL_FIELD,FULL_FIELD
        """;
    String baseSwerve =
        """
        robot,corner,driveMotorId,turnMotorId,cancoderId,encoderOffsetRot,invertDrive,invertTurn
        FUEL,FL,2,1,21,0.10,false,false
        FUEL,FR,4,3,22,-0.12,true,false
        FUEL,BL,6,5,23,-0.46,false,false
        FUEL,BR,8,7,24,-0.03,true,false
        CHASSIS_3,FL,7,8,23,0.12,false,false
        CHASSIS_3,FR,1,2,20,-0.29,true,false
        CHASSIS_3,BL,5,6,22,0.02,false,false
        CHASSIS_3,BR,3,4,21,0.47,true,false
        """;
    String baseMechs =
        """
        robot,mechanism,motorId,canBus,statorLimitAmps,supplyLimitAmps,slipCurrentAmps,gravityType,kP,kI,kD,kS,kV,kA,kG,minPosRot,maxPosRot,followerMotorId,invertFollower,motorInverted,gearRatio
        FUEL,SwerveDriveFL,2,Drivetrain,60.0,40.0,60.0,NONE,0.90,0.0,0.0,0.14,0.79,0.10,0.0,-10000.0,10000.0,-1,false,false,6.3947
        CHASSIS_3,SwerveDriveFL,7,Drivetrain,60.0,40.0,60.0,NONE,0.90,0.0,0.0,0.14,0.79,0.10,0.0,-10000.0,10000.0,-1,false,false,6.3947
        """;
    String baseRange =
        """
        distanceMeters,shooterRps,hoodRotations,timeOfFlightSec
        1.22,33.33,0.00,0.22
        2.84,36.67,3.90,0.40
        """;

    // Blank shooterRps, hoodRotations, and timeOfFlightSec cells must each fail validateStrict().
    String[][] blankRangeCases = {
      {"shooterRps", "distanceMeters,shooterRps,hoodRotations,timeOfFlightSec\n1.22,,0.00,0.22\n"},
      {
        "hoodRotations",
        "distanceMeters,shooterRps,hoodRotations,timeOfFlightSec\n1.22,33.33,,0.22\n"
      },
      {
        "timeOfFlightSec",
        "distanceMeters,shooterRps,hoodRotations,timeOfFlightSec\n1.22,33.33,0.00,\n"
      }
    };
    for (String[] tc : blankRangeCases) {
      FluxFig fig =
          FluxFig.fromCsvMap(
              Map.of(
                  "parameters.csv",
                  baseParams,
                  "swerve_modules.csv",
                  baseSwerve,
                  "mechanisms.csv",
                  baseMechs,
                  "range_table.csv",
                  tc[1]),
              "CHASSIS_3");
      List<String> errs = fig.validateStrict();
      check(
          errs.stream().anyMatch(e -> e.contains("range_table.csv") && e.contains(tc[0])),
          "Blank range_table.csv cell '" + tc[0] + "' must fail validateStrict(), got " + errs);
    }

    // Deleting CHASSIS_3,SwerveDriveFL while CHASSIS_3 is in swerve_modules.csv must fail.
    String noChassis3SwerveFl = baseMechs.replaceFirst("(?m)^CHASSIS_3,SwerveDriveFL,.*\\n", "");
    FluxFig missingFlFig =
        FluxFig.fromCsvMap(
            Map.of(
                "parameters.csv",
                baseParams,
                "swerve_modules.csv",
                baseSwerve,
                "mechanisms.csv",
                noChassis3SwerveFl,
                "range_table.csv",
                baseRange),
            "CHASSIS_3");
    List<String> missingFlErrs = missingFlFig.validateStrict();
    check(
        missingFlErrs.stream()
            .anyMatch(e -> e.contains("CHASSIS_3") && e.contains("SwerveDriveFL")),
        "Deleting CHASSIS_3,SwerveDriveFL must fail validateStrict(), got " + missingFlErrs);

    // Invalid fieldProfile typo (e.g. SHOP_30X30) must fail validateStrict(), while blank passes.
    String badFieldParams =
        baseParams.replace(
            "fieldProfile,FULL_FIELD,FULL_FIELD,FULL_FIELD",
            "fieldProfile,FULL_FIELD,FULL_FIELD,SHOP_30X30");
    FluxFig badFieldFig =
        FluxFig.fromCsvMap(
            Map.of(
                "parameters.csv",
                badFieldParams,
                "swerve_modules.csv",
                baseSwerve,
                "mechanisms.csv",
                baseMechs,
                "range_table.csv",
                baseRange),
            "CHASSIS_3");
    List<String> badFieldErrs = badFieldFig.validateStrict();
    check(
        badFieldErrs.stream().anyMatch(e -> e.contains("fieldProfile") && e.contains("SHOP_30X30")),
        "Invalid fieldProfile 'SHOP_30X30' must fail validateStrict(), got " + badFieldErrs);

    String blankFieldParams =
        baseParams.replace("fieldProfile,FULL_FIELD,FULL_FIELD,FULL_FIELD", "fieldProfile,,,");
    FluxFig blankFieldFig =
        FluxFig.fromCsvMap(
            Map.of(
                "parameters.csv",
                blankFieldParams,
                "swerve_modules.csv",
                baseSwerve,
                "mechanisms.csv",
                baseMechs,
                "range_table.csv",
                baseRange),
            "CHASSIS_3");
    check(
        blankFieldFig.validateStrict().isEmpty(),
        "Blank optional fieldProfile must pass validateStrict(): "
            + blankFieldFig.validateStrict());
  }

  private static void testEachCurrentLimitRuleRejectsAloneWithExactMessage() {
    String params = "key,DEFAULT,COMP_2027\ncontrollerProfile,SYSTEMCORE_2027,SYSTEMCORE_2027\n";
    String header =
        "robot,mechanism,motorId,canBus,statorLimitAmps,supplyLimitAmps,slipCurrentAmps,gravityType,kP,kI,kD,kS,kV,kA,kG,minPosRot,maxPosRot\n";

    // Baseline at exact boundary (60.0 stator, 40.0 supply, 60.0 slip) must pass with 0 errors.
    String exactPass =
        header + "COMP_2027,TestMech,1,can_s0,60.0,40.0,60.0,NONE,0.1,0,0,0,0,0,0,0,10\n";
    List<String> passErrors =
        FluxFig.fromCsvMap(
                Map.of("parameters.csv", params, "mechanisms.csv", exactPass), "COMP_2027")
            .validateStrict();
    check(passErrors.isEmpty(), "Exact 60/40/60 boundary must pass: " + passErrors);

    // Single violation: stator = 60.1 (slip=60.0, supply=40.0).
    String badStator =
        header + "COMP_2027,TestMech,1,can_s0,60.1,40.0,60.0,NONE,0.1,0,0,0,0,0,0,0,10\n";
    List<String> statorErrors =
        FluxFig.fromCsvMap(
                Map.of("parameters.csv", params, "mechanisms.csv", badStator), "COMP_2027")
            .validateStrict();
    check(
        List.of("COMP_2027:TestMech stator/slip current limit must be in (0, 60] A (60.1A / 60.0A)")
            .equals(statorErrors),
        "Expected exact single stator violation, got: " + statorErrors);

    // Single violation: slip = 60.1 (stator=60.0, supply=40.0).
    String badSlip =
        header + "COMP_2027,TestMech,1,can_s0,60.0,40.0,60.1,NONE,0.1,0,0,0,0,0,0,0,10\n";
    List<String> slipErrors =
        FluxFig.fromCsvMap(Map.of("parameters.csv", params, "mechanisms.csv", badSlip), "COMP_2027")
            .validateStrict();
    check(
        List.of("COMP_2027:TestMech stator/slip current limit must be in (0, 60] A (60.0A / 60.1A)")
            .equals(slipErrors),
        "Expected exact single slip violation, got: " + slipErrors);

    // Single violation: supply = 40.1 (stator=60.0, slip=60.0).
    String badSupply =
        header + "COMP_2027,TestMech,1,can_s0,60.0,40.1,60.0,NONE,0.1,0,0,0,0,0,0,0,10\n";
    List<String> supplyErrors =
        FluxFig.fromCsvMap(
                Map.of("parameters.csv", params, "mechanisms.csv", badSupply), "COMP_2027")
            .validateStrict();
    check(
        List.of("COMP_2027:TestMech supply current limit must be in (0, 40] A (40.1A)")
            .equals(supplyErrors),
        "Expected exact single supply violation, got: " + supplyErrors);
  }

  private static void testParameterCurrentCapsRejectAtBoundary() {
    String base =
        """
        key,DEFAULT
        driveStatorLimitAmps,60.0
        driveSlipCurrentAmps,60.0
        driveSupplyLimitAmps,40.0
        """;
    check(
        FluxFig.fromCsvMap(Map.of("parameters.csv", base)).validateStrict().isEmpty(),
        "Parameter current caps at exact 60.0/60.0/40.0 boundary must pass");

    List<String> statorErrs =
        FluxFig.fromCsvMap(
                Map.of(
                    "parameters.csv",
                    base.replace("driveStatorLimitAmps,60.0", "driveStatorLimitAmps,60.1")))
            .validateStrict();
    check(
        List.of("parameters.csv [DEFAULT.driveStatorLimitAmps] exceeds 60A stator/slip cap (60.1A)")
            .equals(statorErrs),
        "Expected exact driveStatorLimitAmps cap error, got: " + statorErrs);

    List<String> slipErrs =
        FluxFig.fromCsvMap(
                Map.of(
                    "parameters.csv",
                    base.replace("driveSlipCurrentAmps,60.0", "driveSlipCurrentAmps,60.1")))
            .validateStrict();
    check(
        List.of("parameters.csv [DEFAULT.driveSlipCurrentAmps] exceeds 60A stator/slip cap (60.1A)")
            .equals(slipErrs),
        "Expected exact driveSlipCurrentAmps cap error, got: " + slipErrs);

    List<String> supplyErrs =
        FluxFig.fromCsvMap(
                Map.of(
                    "parameters.csv",
                    base.replace("driveSupplyLimitAmps,40.0", "driveSupplyLimitAmps,40.1")))
            .validateStrict();
    check(
        List.of("parameters.csv [DEFAULT.driveSupplyLimitAmps] exceeds 40A supply cap (40.1A)")
            .equals(supplyErrs),
        "Expected exact driveSupplyLimitAmps cap error, got: " + supplyErrs);
  }

  private static void testAprilTagsSpecFieldBoundsAndMechanismMoiKgM2() throws Exception {
    String validParams =
        """
        key,DEFAULT,COMP_2027
        controllerProfile,SYSTEMCORE_2027,SYSTEMCORE_2027
        fieldLengthMeters,16.54,16.54
        fieldWidthMeters,8.07,8.07
        """;
    String validTags =
        """
        id,xMeters,yMeters,zMeters,rollDeg,pitchDeg,yawDeg
        1,1.25,2.50,1.12,0.0,0.0,180.0
        2,15.29,5.57,1.45,0.0,15.0,0.0
        """;
    String validMechs =
        """
        robot,mechanism,motorId,canBus,statorLimitAmps,supplyLimitAmps,slipCurrentAmps,gravityType,kP,kI,kD,kS,kV,kA,kG,minPosRot,maxPosRot,followerMotorId,invertFollower,motorInverted,gearRatio,moiKgM2
        COMP_2027,Flywheel,11,can_s2,60.0,40.0,60.0,NONE,0.35,0,0,0.2,0.12,0.01,0,-100,100,-1,false,false,1.5,0.0085
        """;

    FluxFig validFig =
        FluxFig.fromCsvMap(
            Map.of(
                "parameters.csv",
                validParams,
                "apriltags.csv",
                validTags,
                "mechanisms.csv",
                validMechs),
            "COMP_2027");
    check(
        validFig.validateStrict().isEmpty(), "Valid apriltags + field bounds + moiKgM2 must pass");
    List<AprilTagSpec> tags = validFig.getAprilTags();
    check(tags.size() == 2 && tags.get(0).id() == 1 && tags.get(1).id() == 2, "Expected 2 tags");
    check(Math.abs(tags.get(1).zMeters() - 1.45) < 1e-6, "Tag 2 zMeters=1.45");
    check(
        Math.abs(validFig.getMechanismSpec("COMP_2027", "Flywheel").moiKgM2() - 0.0085) < 1e-9,
        "Flywheel moiKgM2=0.0085");

    // 21-arg compatibility constructor defaults moiKgM2 to 0.0 and preserves it across withCanBus.
    MechanismSpec compat21 =
        new MechanismSpec(
            "COMP_2027",
            "Arm",
            12,
            "can_s2",
            50.0,
            35.0,
            50.0,
            "ARM_COSINE",
            2.0,
            0.0,
            0.0,
            0.1,
            0.2,
            0.01,
            0.4,
            -0.5,
            0.5,
            -1,
            false,
            true,
            25.0);
    check(compat21.moiKgM2() == 0.0, "21-arg MechanismSpec constructor must default moiKgM2=0.0");
    check(
        Math.abs(
                validFig.getMechanismSpec("COMP_2027", "Flywheel").withCanBus("Mech").moiKgM2()
                    - 0.0085)
            < 1e-9,
        "withCanBus must preserve moiKgM2");

    // Negative moiKgM2 rejected.
    String badMoiMechs = validMechs.replace("0.0085", "-0.002");
    check(
        FluxFig.fromCsvMap(
                Map.of("parameters.csv", validParams, "mechanisms.csv", badMoiMechs), "COMP_2027")
            .validateStrict()
            .stream()
            .anyMatch(e -> e.contains("moiKgM2")),
        "Negative moiKgM2 must fail validateStrict()");

    // Invalid AprilTags: negative id, duplicate id, out-of-range zMeters (-0.6 and 5.1), NaN angle.
    String badTags =
        """
        id,xMeters,yMeters,zMeters,rollDeg,pitchDeg,yawDeg
        -1,1.0,2.0,1.0,0,0,0
        5,1.0,2.0,-0.6,0,0,0
        5,2.0,2.0,5.1,0,0,0
        7,1.0,2.0,1.0,NaN,0,0
        """;
    List<String> tagErrs =
        FluxFig.fromCsvMap(Map.of("parameters.csv", validParams, "apriltags.csv", badTags))
            .validateStrict();
    check(
        tagErrs.stream().anyMatch(e -> e.contains("AprilTag id must be >= 0")),
        "Negative AprilTag id must fail: " + tagErrs);
    check(
        tagErrs.stream().anyMatch(e -> e.contains("Duplicate AprilTag id in apriltags.csv: 5")),
        "Duplicate AprilTag id must fail: " + tagErrs);
    check(
        tagErrs.stream().filter(e -> e.contains("zMeters must be in [-0.5, 5.0]")).count() == 2,
        "Both zMeters=-0.6 and zMeters=5.1 must fail: " + tagErrs);
    check(
        tagErrs.stream().anyMatch(e -> e.contains("apriltags.csv") && e.contains("non-finite")),
        "NaN angle in apriltags.csv must fail: " + tagErrs);

    // Invalid fieldLengthMeters / fieldWidthMeters (<= 1.0 or NaN).
    String badFieldDims =
        """
        key,DEFAULT
        fieldLengthMeters,1.0
        fieldWidthMeters,0.5
        """;
    List<String> dimErrs =
        FluxFig.fromCsvMap(Map.of("parameters.csv", badFieldDims)).validateStrict();
    check(
        dimErrs.stream().anyMatch(e -> e.contains("fieldLengthMeters") && e.contains("> 1.0")),
        "fieldLengthMeters=1.0 must fail: " + dimErrs);
    check(
        dimErrs.stream().anyMatch(e -> e.contains("fieldWidthMeters") && e.contains("> 1.0")),
        "fieldWidthMeters=0.5 must fail: " + dimErrs);
  }

  private static void testFluxJsonEscapingFormattingAndFlatObjectParsing() {
    String raw = "quote:\" slash:\\ bs:\b ff:\f nl:\n cr:\r tab:\t nul:\u0000 esc:\u001b us:\u001f";
    String escaped = FluxJson.escape(raw);
    check(escaped.contains("\\\""), "Must escape double quote");
    check(escaped.contains("\\\\"), "Must escape backslash");
    check(escaped.contains("\\b") && escaped.contains("\\f"), "Must escape \\b and \\f");
    check(
        escaped.contains("\\n") && escaped.contains("\\r") && escaped.contains("\\t"),
        "Must escape \\n \\r \\t");
    check(
        escaped.contains("\\u0000") && escaped.contains("\\u001b") && escaped.contains("\\u001f"),
        "Must escape control chars < 0x20");

    check("null".equals(FluxJson.quote(null)), "quote(null) must return null literal");
    check("null".equals(FluxJson.formatDouble(Double.NaN)), "formatDouble(NaN) must return null");
    check(
        "null".equals(FluxJson.formatDouble(Double.POSITIVE_INFINITY)),
        "formatDouble(+Inf) -> null");
    check(
        "null".equals(FluxJson.formatDouble(Double.NEGATIVE_INFINITY)),
        "formatDouble(-Inf) -> null");
    check("12.345".equals(FluxJson.formatDouble(12.345)), "formatDouble(12.345)");

    String complexJson =
        "{\n"
            + "  \"msg\": "
            + FluxJson.quote(raw)
            + ",\n"
            + "  \"tricky\": \"a:b,c{d}e[f]\\\"g\",\n"
            + "  \"count\": 42,\n"
            + "  \"ratio\": -3.5e1,\n"
            + "  \"ok\": true,\n"
            + "  \"missing\": null,\n"
            + "  \"notes\": [\"one, two\", \"three:four\"]\n"
            + "}";
    Map<String, String> parsed = FluxJson.parseFlatObject(complexJson);
    check(
        raw.equals(FluxJson.requireString(parsed, "msg")), "Escaped control chars must round-trip");
    check(
        "a:b,c{d}e[f]\"g".equals(FluxJson.requireString(parsed, "tricky")),
        "Embedded delimiters must parse cleanly");
    check(FluxJson.requireBoolean(parsed, "ok"), "requireBoolean true");
    check(FluxJson.optionalLong(parsed, "count").orElse(-1L) == 42L, "optionalLong 42");
    check(
        Math.abs(FluxJson.optionalDouble(parsed, "ratio").orElse(0.0) + 35.0) < 1e-6,
        "optionalDouble -35.0");
    check(
        FluxJson.optionalString(parsed, "missing").isEmpty(), "JSON null -> empty optionalString");
    check(
        FluxJson.optionalDouble(parsed, "missing").isEmpty(), "JSON null -> empty optionalDouble");
    check(FluxJson.optionalLong(parsed, "missing").isEmpty(), "JSON null -> empty optionalLong");

    for (String malformed :
        List.of("", "[]", "{\"a\":1,}", "{\"a\":}", "{\"a\":\"unclosed", "{\"a\":1} extra")) {
      boolean threw = false;
      try {
        FluxJson.parseFlatObject(malformed);
      } catch (IllegalArgumentException expected) {
        threw = true;
      }
      check(threw, "Malformed JSON must throw IllegalArgumentException: " + malformed);
    }
  }

  private static void testFluxContractsFailClosedRoundTrip() {
    check(
        "/tmp/flux-robot-state".equals(FluxContracts.ROBOT_STATE_HEARTBEAT_REMOTE_PATH),
        "Heartbeat path");
    check("run-meta.json".equals(FluxContracts.RUN_META_FILENAME), "run-meta.json");
    check("tray-run-meta.json".equals(FluxContracts.TRAY_RUN_META_FILENAME), "tray-run-meta.json");
    check("manifest.json".equals(FluxContracts.MANIFEST_FILENAME), "manifest.json");
    check(
        "system-snapshot.txt".equals(FluxContracts.SYSTEM_SNAPSHOT_FILENAME),
        "system-snapshot.txt");
    check(
        "/tmp/fluxfig-tuned-snapshot.txt".equals(FluxContracts.TUNED_SNAPSHOT_REMOTE_PATH),
        "tuned snapshot path");
    check("deploy-stamp.json".equals(FluxContracts.DEPLOY_STAMP_FILENAME), "deploy-stamp.json");
    check("configSha".equals(FluxContracts.CONFIG_SHA_KEY), "configSha key");
    check("configSha256".equals(FluxContracts.CONFIG_SHA256_KEY), "configSha256 key");
    check("ConfigSHA256".equals(FluxContracts.LOG_CONFIG_SHA256_KEY), "ConfigSHA256 key");

    FluxContracts.RobotStateHeartbeat hb =
        new FluxContracts.RobotStateHeartbeat(
            "DISABLED", false, false, 1_700_000_000_000L, 42_500L, "FUEL");
    FluxContracts.RobotStateHeartbeat hbReparsed =
        FluxContracts.RobotStateHeartbeat.parse(hb.format());
    check(hb.equals(hbReparsed), "RobotStateHeartbeat round-trip with monoMs");

    // Older producer omitting MONO_MS parses cleanly with monoMs = -1L.
    FluxContracts.RobotStateHeartbeat legacyHb =
        FluxContracts.RobotStateHeartbeat.parse(
            "STATE=ENABLED\n"
                + "ENABLED=true\n"
                + "FMS=false\n"
                + "EPOCH_MS=1700000000000\n"
                + "ROBOT_ID=CHASSIS_3\n"
                + "PID=991\n");
    check(
        legacyHb.monoMs() == -1L && legacyHb.enabled() && "CHASSIS_3".equals(legacyHb.robotId()),
        "Legacy heartbeat without MONO_MS must parse with monoMs=-1");

    for (String badHb :
        List.of(
            "",
            "STATE=DISABLED\nENABLED=true\nFMS=false\nEPOCH_MS=1700000000000\nROBOT_ID=FUEL\n",
            "STATE=DISABLED\nENABLED=false\nFMS=false\nEPOCH_MS=0\nROBOT_ID=FUEL\n",
            "STATE=DISABLED\nENABLED=false\nFMS=false\nEPOCH_MS=1700000000000\n")) {
      boolean threw = false;
      try {
        FluxContracts.RobotStateHeartbeat.parse(badHb);
      } catch (IllegalArgumentException expected) {
        threw = true;
      }
      check(threw, "Invalid heartbeat must fail closed: " + badHb);
    }

    FluxContracts.PackageManifest mf =
        new FluxContracts.PackageManifest(
            "flux-roborio-2027.fluxpkg.zip",
            "roborio-2026",
            "STABLE",
            "2a24970",
            false,
            "a1b2c3d4",
            "pit-laptop");
    check(
        mf.equals(FluxContracts.PackageManifest.fromJson(mf.toJson())),
        "PackageManifest round-trip");

    // Missing targetPlatform must NEVER default to systemcore-2027!
    String missingPlatformJson =
        "{\"packageName\":\"pkg\",\"channel\":\"STABLE\",\"gitSha\":\"abc\",\"gitDirty\":false,\"configSha\":\"12345678\",\"authorLaptop\":\"pit\"}";
    boolean missingPlatformThrew = false;
    try {
      FluxContracts.PackageManifest.fromJson(missingPlatformJson);
    } catch (IllegalArgumentException expected) {
      missingPlatformThrew = true;
    }
    check(
        missingPlatformThrew,
        "PackageManifest.fromJson must fail closed when targetPlatform is missing");

    FluxContracts.RunMeta rm =
        new FluxContracts.RunMeta(
            "FUEL",
            "FUEL:snappy",
            "a1b2c3d4",
            "2a24970",
            "EXPERIMENTAL",
            "01_crawl_1p5mps",
            20,
            "BAT-01",
            "2026-B01",
            "NOMINAL",
            FluxContracts.SOURCE_ROBOT,
            FluxContracts.SOURCE_GUESSED);
    FluxContracts.RunMeta rmReparsed = FluxContracts.RunMeta.fromJson(rm.toJson());
    check(rm.equals(rmReparsed), "RunMeta round-trip with robot/guessed source tags");

    boolean badSourceThrew = false;
    try {
      FluxContracts.RunMeta.fromJson(rm.toJson().replace("\"robot\"", "\"fabricated\""));
    } catch (IllegalArgumentException expected) {
      badSourceThrew = true;
    }
    check(badSourceThrew, "RunMeta.fromJson must reject invalid source tag");

    check(
        "robot-identity.txt".equals(FluxContracts.ROBOT_IDENTITY_FILENAME),
        "robot-identity.txt filename");
    check(
        List.of("COMP_2027", "PRACTICE_2027", "FUEL", "CORAL", "CHASSIS_3")
            .equals(FluxContracts.KNOWN_ROBOT_IDS),
        "KNOWN_ROBOT_IDS canonical list");
    for (String validId : FluxContracts.KNOWN_ROBOT_IDS) {
      check(FluxContracts.isKnownRobotId(validId), "Known robot ID accepted: " + validId);
      check(
          validId.equals(
              FluxContracts.normalizeRobotId(
                  "  " + validId.toLowerCase(java.util.Locale.ROOT) + " ")),
          "normalizeRobotId trims and uppercases: " + validId);
    }
    check(!FluxContracts.isKnownRobotId(null), "null is not a known robot ID");
    for (String badId :
        List.of(
            "",
            "   ",
            "BOGUS",
            "CHASSIS_4",
            "FEUL",
            "UNKNOWN",
            "DEFAULT",
            "COMP",
            "PRACTICE",
            "FUEL:snappy",
            "../evil")) {
      check(!FluxContracts.isKnownRobotId(badId), "Unknown robot ID rejected: " + badId);
      boolean rejected = false;
      try {
        FluxContracts.normalizeRobotId(badId);
      } catch (IllegalArgumentException expected) {
        rejected = true;
      }
      check(rejected, "normalizeRobotId must throw for: " + badId);
    }
    boolean nullRejected = false;
    try {
      FluxContracts.normalizeRobotId(null);
    } catch (IllegalArgumentException expected) {
      nullRejected = true;
    }
    check(nullRejected, "normalizeRobotId must throw for null");
  }

  private static void testStrictPresetKeysAndParameterBoundsPt15() {
    String baseParams =
        """
        key,DEFAULT,FUEL,COMP_2027
        controllerProfile,ROBORIO_CANIVORE_2026,ROBORIO_CANIVORE_2026,SYSTEMCORE_2027
        loopPeriodMs,20,20,5
        swerveCanBus,Drivetrain,Drivetrain,can_s0
        mechCanBus,Mech,Mech,can_s2
        auxCanBus,rio,rio,can_s4
        maxLinearSpeedMps,4.5,4.5,4.8
        maxAngularSpeedRadPerSec,4.71,4.71,10.5
        shopLengthMeters,5.0,5.0,5.0
        shopWidthMeters,3.0,3.0,3.0
        """;
    check(
        FluxFig.fromCsvMap(Map.of("parameters.csv", baseParams)).validateStrict().isEmpty(),
        "PT-15 baseline must pass");

    // Behavioral preset typo key must throw instead of silently appending.
    boolean unknownKeyRejected = false;
    try {
      FluxFig.mergeBehavioralPresetParametersCsv(
          baseParams, "key,DEFAULT\nmaxLinearSpeedMpss,1.5\n", "FUEL");
    } catch (IllegalArgumentException expected) {
      unknownKeyRejected = true;
    }
    check(unknownKeyRejected, "Behavioral preset must reject unknown typo key maxLinearSpeedMpss");

    // Bounds: maxLinearSpeedMps in [0.25, 6.0].
    check(
        FluxFig.fromCsvMap(
                Map.of("parameters.csv", baseParams.replace("4.5,4.5,4.8", "0.25,6.0,4.8")))
            .validateStrict()
            .isEmpty(),
        "maxLinearSpeedMps exact bounds [0.25, 6.0] must pass");
    for (String badLin : List.of("0.24", "6.01")) {
      List<String> errs =
          FluxFig.fromCsvMap(
                  Map.of("parameters.csv", baseParams.replace("4.5,4.5,4.8", badLin + ",4.5,4.8")))
              .validateStrict();
      check(
          errs.stream().anyMatch(e -> e.contains("maxLinearSpeedMps")),
          "maxLinearSpeedMps=" + badLin + " must fail: " + errs);
    }

    // Bounds: maxAngularSpeedRadPerSec in [0.5, 12.0].
    check(
        FluxFig.fromCsvMap(
                Map.of("parameters.csv", baseParams.replace("4.71,4.71,10.5", "0.5,12.0,10.5")))
            .validateStrict()
            .isEmpty(),
        "maxAngularSpeedRadPerSec exact bounds [0.5, 12.0] must pass");
    for (String badAng : List.of("0.49", "12.01")) {
      List<String> errs =
          FluxFig.fromCsvMap(
                  Map.of(
                      "parameters.csv",
                      baseParams.replace("4.71,4.71,10.5", badAng + ",4.71,10.5")))
              .validateStrict();
      check(
          errs.stream().anyMatch(e -> e.contains("maxAngularSpeedRadPerSec")),
          "maxAngularSpeedRadPerSec=" + badAng + " must fail: " + errs);
    }

    // Bounds: shopLengthMeters / shopWidthMeters strictly > 1.0.
    List<String> shopErrs =
        FluxFig.fromCsvMap(
                Map.of(
                    "parameters.csv",
                    baseParams
                        .replace("shopLengthMeters,5.0,5.0,5.0", "shopLengthMeters,1.0,5.0,5.0")
                        .replace("shopWidthMeters,3.0,3.0,3.0", "shopWidthMeters,0.9,3.0,3.0")))
            .validateStrict();
    check(
        shopErrs.stream().anyMatch(e -> e.contains("shopLengthMeters"))
            && shopErrs.stream().anyMatch(e -> e.contains("shopWidthMeters")),
        "shopLengthMeters=1.0 and shopWidthMeters=0.9 must fail: " + shopErrs);

    // loopPeriodMs exact positive integer in [1, 100] (rejects "20.0", "0", "101").
    for (String badPeriod : List.of("20.0", "0", "101")) {
      List<String> errs =
          FluxFig.fromCsvMap(
                  Map.of("parameters.csv", baseParams.replace("20,20,5", badPeriod + ",20,5")))
              .validateStrict();
      check(
          errs.stream().anyMatch(e -> e.contains("loopPeriodMs")),
          "loopPeriodMs=" + badPeriod + " must fail: " + errs);
    }

    // auxCanBus rejects CTRE CANivore names (Drivetrain / CANdace) on roboRIO profiles.
    for (String badAux : List.of("Drivetrain", "CANdace")) {
      List<String> errs =
          FluxFig.fromCsvMap(
                  Map.of(
                      "parameters.csv",
                      baseParams.replace("rio,rio,can_s4", "rio," + badAux + ",can_s4")))
              .validateStrict();
      check(
          errs.stream().anyMatch(e -> e.contains("auxCanBus") && e.contains("FUEL")),
          "roboRIO auxCanBus=" + badAux + " must fail: " + errs);
    }
  }

  private static void testUnifiedStructuralKeySetsAndSwerveTuningGuardsPt18() {
    check(
        FluxFig.STRUCTURAL_PARAMETER_KEYS.contains("loopperiodms")
            && FluxFig.STRUCTURAL_PARAMETER_KEYS.contains("drivestatorlimitamps")
            && FluxFig.STRUCTURAL_PARAMETER_KEYS.contains("drivesupplylimitamps")
            && FluxFig.STRUCTURAL_PARAMETER_KEYS.contains("driveslipcurrentamps"),
        "Unified STRUCTURAL_PARAMETER_KEYS must contain loopperiodms and drive current caps");
    check(
        FluxFig.isStructuralParameterKey("loopPeriodMs")
            && FluxFig.isHardwareTopologyParameterKey("driveStatorLimitAmps"),
        "Both structural/topology helpers must consult unified STRUCTURAL_PARAMETER_KEYS");
    check(
        FluxFig.STRUCTURAL_SWERVE_COLUMNS.containsAll(
            List.of(
                "robot",
                "corner",
                "driveid",
                "turnid",
                "cancoderid",
                "driveinverted",
                "turninverted",
                "encoderoffsetrot",
                "canbus")),
        "STRUCTURAL_SWERVE_COLUMNS must export all required structural swerve columns");
    check(
        FluxFig.STRUCTURAL_MECHANISM_COLUMNS.contains("statorlimitamps")
            && FluxFig.STRUCTURAL_MECHANISM_COLUMNS.contains("motorid"),
        "STRUCTURAL_MECHANISM_COLUMNS must be exported");

    FluxFig fig =
        FluxFig.fromCsvMap(
            Map.of(
                "parameters.csv",
                "key,DEFAULT\nloopPeriodMs,20\ndriveStatorLimitAmps,60.0\nmaxLinearSpeedMps,4.5\n"),
            "DEFAULT");
    boolean blockedLoopPeriod = false;
    try {
      fig.registerTunableParameters("loopPeriodMs");
    } catch (IllegalArgumentException expected) {
      blockedLoopPeriod = true;
    }
    check(blockedLoopPeriod, "registerTunableParameters must block loopPeriodMs");

    for (String col :
        List.of(
            "robot",
            "corner",
            "driveId",
            "driveMotorId",
            "turnId",
            "turnMotorId",
            "cancoderId",
            "driveInverted",
            "invertDrive",
            "turnInverted",
            "invertTurn",
            "encoderOffsetRot",
            "canBus")) {
      boolean blocked = false;
      try {
        fig.registerTunableTableCell("swerve_modules", "FL", col);
      } catch (IllegalArgumentException expected) {
        blocked = true;
      }
      check(blocked, "registerTunableTableCell must block swerve_modules." + col);
    }
  }

  private static void testProfileOverrideIsolationOverlaySnapshotsPromoteTuningAndCsvRfc4180()
      throws Exception {
    // FIG-05: FUEL cell override on DEFAULT row must NEVER leak onto CORAL or CHASSIS_3.
    String params =
        "key,DEFAULT,FUEL,FUEL:snappy,CORAL,CHASSIS_3\nmaxLinearSpeedMps,4.5,4.5,4.8,4.5,4.5\n";
    String presets =
        """
        robot,presetName,carriageMeters,armAngleDeg
        DEFAULT,L1,0.15,10.0
        DEFAULT,L4,1.20,-25.0
        """;
    String range =
        """
        robot,preset,distanceMeters,shooterRps,hoodRot,feederRps,indexerRps
        FUEL,SHORT,1.35,33.0,0.0,40.0,45.0
        FUEL,MID,2.08,35.0,2.8,45.0,45.0
        FUEL,LONG,3.92,39.0,6.8,50.0,50.0
        """;

    FluxFig fig =
        FluxFig.fromCsvMap(
            Map.of(
                "parameters.csv",
                params,
                "elevator_presets.csv",
                presets,
                "range_table.csv",
                range),
            "FUEL");
    fig.setTableCellOverride("elevator_presets", "FUEL", "L4", "carriageMeters", 1.42);
    ElevatorPreset fuelL4 = fig.getRequiredRowByKey("elevator_presets", "L4", ElevatorPreset.class);
    ElevatorPreset coralL4 =
        fig.getRowByKey("elevator_presets", "CORAL", "L4", ElevatorPreset.class).orElseThrow();
    ElevatorPreset chassis3L4 =
        fig.getRowByKey("elevator_presets", "CHASSIS_3", "L4", ElevatorPreset.class).orElseThrow();
    check(Math.abs(fuelL4.carriageMeters() - 1.42) < 1e-6, "FUEL L4 must reflect override 1.42");
    check(
        Math.abs(coralL4.carriageMeters() - 1.20) < 1e-6,
        "FIG-05: FUEL override must NOT leak to CORAL (got " + coralL4.carriageMeters() + ")");
    check(
        Math.abs(chassis3L4.carriageMeters() - 1.20) < 1e-6,
        "FIG-05: FUEL override must NOT leak to CHASSIS_3 (got "
            + chassis3L4.carriageMeters()
            + ")");

    // FIG-06: Overlay profile containing colon (FUEL:snappy) round-trips through snapshot cleanly.
    fig.setActiveProfile("FUEL:snappy");
    fig.setTableCellOverride("range_table", "FUEL:snappy", "MID", "shooterRps", 37.5);
    String overlaySnap = fig.getEffectiveSnapshot();
    FluxFig rehydrated = FluxFig.fromEffectiveSnapshot(overlaySnap);
    ShotRow snappyMid =
        rehydrated
            .getRowByKey("range_table", "FUEL:snappy", ShotPreset.MID, ShotRow.class)
            .orElseThrow();
    ShotRow baseFuelMid =
        rehydrated.getRowByKey("range_table", "FUEL", ShotPreset.MID, ShotRow.class).orElseThrow();
    check(
        Math.abs(snappyMid.shooterRps() - 37.5) < 1e-6,
        "FIG-06: FUEL:snappy overlay override must round-trip cleanly (got "
            + snappyMid.shooterRps()
            + ")");
    check(
        Math.abs(baseFuelMid.shooterRps() - 35.0) < 1e-6,
        "FIG-06: FUEL base row must remain 35.0 after FUEL:snappy overlay round-trip");

    // FIG-07 + PT-9: promoteSnapshotToDirectory into non-existent targetConfigDir with injected
    // Clock.
    Path freshRoot = createTempDir("fluxfig-promote-newdir");
    Path nonexistentTarget = freshRoot.resolve("brand-new-configs");
    check(!Files.exists(nonexistentTarget), "Target directory must not exist yet");
    Clock fixedClock = Clock.fixed(Instant.parse("2027-03-15T14:30:00Z"), ZoneOffset.UTC);
    ReleaseEntry promoted =
        FluxFig.promoteSnapshotToDirectory(
            overlaySnap, nonexistentTarget, "drive-team", "Fresh dir harvest", fixedClock);
    check(
        Files.isDirectory(nonexistentTarget), "FIG-07: targetConfigDir must be created on promote");
    check(Files.isRegularFile(nonexistentTarget.resolve("releases.csv")), "releases.csv written");
    check(
        Files.isRegularFile(nonexistentTarget.resolve("range_table.csv")),
        "range_table.csv written");
    check(
        "2027-03-15T14:30:00Z".equals(promoted.timestamp()), "PT-9: injected Clock timestamp used");
    FluxFig reloadedNewDir = FluxFig.load(nonexistentTarget, "FUEL:snappy");
    check(
        Math.abs(
                reloadedNewDir
                        .getRowByKey("range_table", "FUEL:snappy", ShotPreset.MID, ShotRow.class)
                        .orElseThrow()
                        .shooterRps()
                    - 37.5)
            < 1e-6,
        "FIG-07: promoted new directory must persist FUEL:snappy override");

    // FIG-08: pollTuning() rejects non-numeric/non-finite dashboard inputs & writes snapshot
    // atomically.
    InMemoryTuningBackend backend = new InMemoryTuningBackend();
    Path atomicSnapFile = freshRoot.resolve("tuned-snapshot.txt");
    reloadedNewDir.setTmpTunedSnapshotPath(atomicSnapFile);
    reloadedNewDir.registerTunableParameters("maxLinearSpeedMps");
    reloadedNewDir.enableTuning(backend);
    backend.putFromDashboard("parameters/maxLinearSpeedMps", "NaN");
    check(reloadedNewDir.pollTuning() == 0, "FIG-08: NaN dashboard value must be rejected");
    backend.putFromDashboard("parameters/maxLinearSpeedMps", "Infinity");
    check(reloadedNewDir.pollTuning() == 0, "FIG-08: Infinity dashboard value must be rejected");
    backend.putFromDashboard("parameters/maxLinearSpeedMps", "not_a_number");
    check(reloadedNewDir.pollTuning() == 0, "FIG-08: non-numeric dashboard value must be rejected");
    check(
        Math.abs(reloadedNewDir.getDouble("maxLinearSpeedMps") - 4.8) < 1e-6,
        "FIG-08: rejected values must not alter live maxLinearSpeedMps");
    backend.putFromDashboard("parameters/maxLinearSpeedMps", "4.25");
    check(
        reloadedNewDir.pollTuning() == 1,
        "FIG-08: valid numeric edit after rejected typos must apply");
    check(Files.isRegularFile(atomicSnapFile), "FIG-08: tuned snapshot written atomically");
    try (Stream<Path> files = Files.list(freshRoot)) {
      check(
          files.noneMatch(p -> p.getFileName().toString().endsWith(".tmp")),
          "FIG-08: no stale .tmp file left after atomic writeTunedSnapshot");
    }

    // FIG-10: interpolateRows rejects Double.NaN / Infinity.
    for (double badX :
        new double[] {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
      boolean threw = false;
      try {
        reloadedNewDir.interpolateTable(
            "range_table", "FUEL", "distanceMeters", badX, ShotRow.class);
      } catch (IllegalArgumentException expected) {
        threw = true;
      }
      check(threw, "FIG-10: interpolateTable must reject non-finite xValue=" + badX);
    }

    // FIG-11: RFC-4180 multiline quoted CSV, CR quoting, and preserved quoted whitespace.
    String multilineCsv =
        "# Leading comment\n"
            + "name,notes\n"
            + "\"  padded  \",\"line one\n# inner hash line\nline two\"\n";
    FluxFig csvFig = FluxFig.fromCsvMap(Map.of("notes_table.csv", multilineCsv));
    List<Map<String, String>> rows = csvFig.getTable("notes_table");
    check(
        rows.size() == 1, "FIG-11: multiline quoted cell must parse as 1 row, got " + rows.size());
    check(
        "  padded  ".equals(rows.get(0).get("name")),
        "FIG-11: quoted whitespace must be preserved");
    check(
        "line one\n# inner hash line\nline two".equals(rows.get(0).get("notes")),
        "FIG-11: multiline quoted cell with inner # must be preserved");
    check(
        "\"a\rb\"".equals(FluxFigCsvCodec.formatCsvCell("a\rb")),
        "FIG-11: formatCsvCell must quote carriage returns");
  }

  private static void testReloadValidationExpectedShaProductionLockAndWpiLogFlushAndEdgeCases()
      throws Exception {
    Path dir = createTempDir("fluxfig-fig-d01");
    String validParams = "key,DEFAULT\nmaxLinearSpeedMps,4.5\ndriveStatorLimitAmps,60.0\n";
    Files.writeString(dir.resolve("parameters.csv"), validParams, StandardCharsets.UTF_8);

    // Verify reload() rejects invalid candidate CSVs BEFORE swapping live maps.
    FluxFig fig = FluxFig.load(dir, "DEFAULT");
    String goodSha = fig.getConfigSha256();
    Files.writeString(
        dir.resolve("parameters.csv"),
        "key,DEFAULT\nmaxLinearSpeedMps,4.5\ndriveStatorLimitAmps,99.0\n",
        StandardCharsets.UTF_8);
    boolean reloadRejected = false;
    try {
      fig.reload();
    } catch (IllegalStateException expected) {
      reloadRejected = true;
    }
    check(reloadRejected, "FIG-D01: reload() must reject invalid candidate CSVs");
    check(
        goodSha.equals(fig.getConfigSha256())
            && Math.abs(fig.getDouble("driveStatorLimitAmps") - 60.0) < 1e-6,
        "FIG-D01: failed reload() must preserve previous valid live maps untouched");

    // Verify reload() enforces expectedConfigSha256() in active-profile.txt.
    Files.writeString(dir.resolve("parameters.csv"), validParams, StandardCharsets.UTF_8);
    Files.writeString(
        dir.resolve(FluxFig.ACTIVE_PROFILE_FILE),
        FluxFig.formatActiveProfileDirective("DEFAULT", Mode.PRODUCTION, "deadbeef"),
        StandardCharsets.UTF_8);
    boolean shaMismatchRejected = false;
    try {
      fig.reload();
    } catch (IllegalStateException expected) {
      shaMismatchRejected = expected.getMessage().contains("ConfigSHA256 mismatch");
    }
    check(shaMismatchRejected, "FIG-D01: reload() must reject expectedConfigSha256 mismatch");

    // Verify loadProduction() stays locked against active-profile.txt mode=TUNING across reload().
    Files.writeString(
        dir.resolve(FluxFig.ACTIVE_PROFILE_FILE),
        FluxFig.formatActiveProfileDirective("DEFAULT", Mode.TUNING, goodSha),
        StandardCharsets.UTF_8);
    FluxFig prodFig = FluxFig.loadProduction(dir, "DEFAULT");
    check(prodFig.getMode() == Mode.PRODUCTION, "loadProduction must start in Mode.PRODUCTION");
    prodFig.reload();
    check(
        prodFig.getMode() == Mode.PRODUCTION,
        "FIG-D01: loadProduction() must stay locked against active-profile.txt mode=TUNING");

    // Verify RS-15 strict directive mismatch rejection vs loadBaseProfileIgnoringDirective
    // recovery.
    Files.writeString(
        dir.resolve("parameters.csv"),
        "key,DEFAULT,FUEL\nmaxLinearSpeedMps,4.5,4.2\ndriveStatorLimitAmps,60.0,60.0\n",
        StandardCharsets.UTF_8);
    Files.writeString(
        dir.resolve(FluxFig.ACTIVE_PROFILE_FILE),
        FluxFig.formatActiveProfileDirective(
            "FUEL", Mode.TUNING, "deadbeef", "EXPERIMENTAL", "live-tuning"),
        StandardCharsets.UTF_8);
    boolean strictLoadThrew = false;
    try {
      FluxFig.load(dir, "FUEL");
    } catch (IllegalStateException expected) {
      strictLoadThrew = expected.getMessage().contains("ConfigSHA256 mismatch");
    }
    check(strictLoadThrew, "RS-15: FluxFig.load(dir, profile) must fail closed on stale SHA");
    FluxFig baseFallback = FluxFig.loadBaseProfileIgnoringDirective(dir, "FUEL");
    check(
        baseFallback.isDirectiveIgnored(),
        "RS-15: loadBaseProfileIgnoringDirective must flag isDirectiveIgnored()");
    check(
        "FUEL".equals(baseFallback.getActiveProfile()),
        "RS-15: base fallback must select requested profile FUEL");
    check(
        baseFallback.getMode() == Mode.PRODUCTION,
        "RS-15: base fallback must force Mode.PRODUCTION even if stale directive asked for TUNING");
    check(
        Math.abs(baseFallback.getDouble("maxLinearSpeedMps") - 4.2) < 1e-6,
        "RS-15: base fallback must load profile parameter overrides from CSV");
    Files.deleteIfExists(dir.resolve(FluxFig.ACTIVE_PROFILE_FILE));

    // Verify FluxWpiLogCodec.Writer.flush() + truncation + empty arrays + CONTROL_FINISH +
    // ts>=100e9.
    Path logPath = createTempFile("fluxfig-wpilog-edge-", ".wpilog");
    try (FluxWpiLogCodec.Writer writer = new FluxWpiLogCodec.Writer(logPath, "EDGE")) {
      int dblId = writer.startEntry("/M/Val", "double", "", 100_000_000_000L);
      int arrId = writer.startEntry("/M/EmptyArr", "double[]", "", 100_000_000_000L);
      int poseArrId = writer.startEntry("/M/EmptyPoses", "struct:Pose2d[]", "", 100_000_000_000L);
      writer.appendDouble(dblId, 120_000_000_000L, 7.5);
      writer.appendDoubleArray(arrId, 120_000_000_000L, new double[0]);
      writer.writeRecord(poseArrId, 120_000_000_000L, new byte[0]);
      writer.flush();

      // Readable immediately after flush() before Writer.close()!
      FluxWpiLogCodec.ParsedLog liveRead = FluxWpiLogCodec.read(logPath);
      check(
          liveRead.getDoubleSeries("/M/Val").size() == 1
              && Math.abs(liveRead.getDoubleSeries("/M/Val").get(0).value() - 7.5) < 1e-6,
          "FIG-D01: Writer.flush() must make records immediately readable on disk");
      check(
          liveRead.getDoubleArraySeries("/M/EmptyArr").get(0).values().length == 0,
          "FIG-14: empty double[] must round-trip");
      check(
          Math.abs(liveRead.getDoubleSeries("/M/EmptyPoses.count").get(0).value() - 0.0) < 1e-6,
          "FIG-14: empty struct:Pose2d[] must report count=0");

      writer.finishEntry(dblId, 125_000_000_000L);
      writer.appendDouble(dblId, 130_000_000_000L, 999.0);
    }

    byte[] fullBytes = Files.readAllBytes(logPath);
    // Truncate mid-record (strip last 5 bytes) — parser must recover prior complete records
    // cleanly.
    byte[] truncated = Arrays.copyOf(fullBytes, fullBytes.length - 5);
    FluxWpiLogCodec.ParsedLog truncParsed =
        FluxWpiLogCodec.parseBuffer(Path.of("truncated.wpilog"), ByteBuffer.wrap(truncated));
    check(
        truncParsed.getDoubleSeries("/M/Val").size() == 1
            && Math.abs(truncParsed.getDoubleSeries("/M/Val").get(0).value() - 7.5) < 1e-6,
        "FIG-14: truncated .wpilog must preserve complete records before truncation point");
  }

  private static void testSnapshotWarmupTraceUnknownProfileAndUsbMountCheck() {
    // DISC-16: REMOTE_CAPTURE_SH_COMMAND must verify /U is mounted in /proc/mounts.
    check(
        FluxSystemSnapshot.REMOTE_CAPTURE_SH_COMMAND.contains("grep -q ' /U ' /proc/mounts"),
        "DISC-16: REMOTE_CAPTURE_SH_COMMAND must verify /U mount in /proc/mounts");

    // PT-21: Single warm-up spike (>16ms at 20ms period) with healthy p99 -> WARN, NOT CRITICAL.
    FluxSystemSnapshot warmupSpike =
        FluxSystemSnapshot.parse(
            """
            [PLATFORM]
            controllerType=ROBORIO
            [LOOP_AND_TIMING]
            loopPeriodMs=20.0
            loopMedianMs=6.8
            loopP99Ms=11.5
            commandSchedulerTraceMaxMs=19.8
            traceOverrunSamples=1
            """);
    List<FluxSystemSnapshot.WatchDecision> warmupDecisions = warmupSpike.evaluate();
    FluxSystemSnapshot.WatchDecision traceWarn =
        warmupDecisions.stream()
            .filter(d -> d.metricName().contains("CommandSchedulerMs"))
            .findFirst()
            .orElseThrow();
    check(
        "WARN".equals(traceWarn.severity()),
        "PT-21: single warm-up trace spike >16ms must be WARN, not CRITICAL: " + traceWarn);

    // Sustained post-warmup overrun (>=3 samples) -> CRITICAL.
    FluxSystemSnapshot sustainedByCount =
        FluxSystemSnapshot.parse(
            """
            [PLATFORM]
            controllerType=ROBORIO
            [LOOP_AND_TIMING]
            loopPeriodMs=20.0
            loopMedianMs=7.5
            loopP99Ms=13.0
            commandSchedulerTraceMaxMs=19.8
            traceOverrunSamples=3
            """);
    FluxSystemSnapshot.WatchDecision traceCritCount =
        sustainedByCount.evaluate().stream()
            .filter(d -> d.metricName().contains("CommandSchedulerMs"))
            .findFirst()
            .orElseThrow();
    check(
        "CRITICAL".equals(traceCritCount.severity()),
        "PT-21: >=3 post-warmup trace overruns >16ms must escalate to CRITICAL: " + traceCritCount);

    // Sustained post-warmup overrun via loopP99Ms > 16ms -> CRITICAL.
    FluxSystemSnapshot sustainedByP99 =
        FluxSystemSnapshot.parse(
            """
            [PLATFORM]
            controllerType=ROBORIO
            [LOOP_AND_TIMING]
            loopPeriodMs=20.0
            loopMedianMs=10.5
            loopP99Ms=18.2
            commandSchedulerTraceMaxMs=19.8
            """);
    FluxSystemSnapshot.WatchDecision traceCritP99 =
        sustainedByP99.evaluate().stream()
            .filter(d -> d.metricName().contains("CommandSchedulerMs"))
            .findFirst()
            .orElseThrow();
    check(
        "CRITICAL".equals(traceCritP99.severity()),
        "PT-21: p99 > 16ms + peak > 16ms must escalate to CRITICAL: " + traceCritP99);

    // FIG-09: UNKNOWN controller must NOT assume 5.0ms loop target or recommend 64-bit ZGC,
    // and JIT alert must use dynamic threshold (48.0 ms at 20 ms conservative period).
    FluxSystemSnapshot unknownSnap =
        FluxSystemSnapshot.parse(
            """
            [PLATFORM]
            controllerType=UNKNOWN
            [LOOP_AND_TIMING]
            loopMedianMs=7.0
            loopP99Ms=12.0
            firstEnablePeakMs=55.0
            [JVM_AND_STORAGE]
            gcCorrelatedLoopSpikes=2
            """);
    List<FluxSystemSnapshot.WatchDecision> unknownDecisions = unknownSnap.evaluate();
    check(
        unknownDecisions.stream().noneMatch(d -> d.metricName().contains("Loop Period Jitter")),
        "FIG-09: UNKNOWN controller must NOT assume 5.0 ms target for p99=12.0 ms: "
            + unknownDecisions);
    FluxSystemSnapshot.WatchDecision unknownGc =
        unknownDecisions.stream()
            .filter(d -> d.metricName().contains("GC Pause"))
            .findFirst()
            .orElseThrow();
    check(
        !unknownGc.actionableDecision().contains("UseZGC"),
        "FIG-09: UNKNOWN controller must never recommend 64-bit ZGC: "
            + unknownGc.actionableDecision());
    FluxSystemSnapshot.WatchDecision jitAlert =
        unknownDecisions.stream()
            .filter(d -> d.metricName().contains("Cold JIT"))
            .findFirst()
            .orElseThrow();
    check(
        "<= 48.0 ms".equals(jitAlert.threshold())
            && jitAlert.anomalySummary().contains("<= 48.0 ms"),
        "FIG-09: JIT alert must format dynamic threshold (<= 48.0 ms), got: " + jitAlert);
  }

  private static void testFluxFigMainCliValidationAndCommands() throws Exception {
    Path nonexistent = Path.of("nonexistent-fluxfig-dir-check");

    // FIG-13: unknown command & missing args fail BEFORE loading configDir.
    ByteArrayOutputStream outBuf = new ByteArrayOutputStream();
    ByteArrayOutputStream errBuf = new ByteArrayOutputStream();
    int unknownCode =
        FluxFigMain.run(
            new String[] {"boguscmd", nonexistent.toString()},
            new PrintStream(outBuf, true, StandardCharsets.UTF_8),
            new PrintStream(errBuf, true, StandardCharsets.UTF_8));
    check(
        unknownCode == 1
            && errBuf.toString(StandardCharsets.UTF_8).contains("Unknown command: boguscmd"),
        "FIG-13: unknown command must exit 1 without touching configDir");

    errBuf.reset();
    int getMissingArgsCode =
        FluxFigMain.run(
            new String[] {"get", nonexistent.toString()},
            new PrintStream(outBuf, true, StandardCharsets.UTF_8),
            new PrintStream(errBuf, true, StandardCharsets.UTF_8));
    check(
        getMissingArgsCode == 1 && errBuf.toString(StandardCharsets.UTF_8).contains("Usage:"),
        "FIG-13: get with missing args must exit 1 before loading configDir");

    // PT-10: pull prints parked message and returns non-zero without referencing FluxFigSheetSync.
    errBuf.reset();
    int pullCode =
        FluxFigMain.run(
            new String[] {"pull", nonexistent.toString()},
            new PrintStream(outBuf, true, StandardCharsets.UTF_8),
            new PrintStream(errBuf, true, StandardCharsets.UTF_8));
    check(
        pullCode != 0 && errBuf.toString(StandardCharsets.UTF_8).contains("PARKED"),
        "PT-10: pull CLI must report parked status and exit non-zero");

    // Valid directory CLI subcommands: validate, sha256, get, tables, snapshot, release, promote.
    Path cfgDir = createTempDir("fluxfig-cli-test");
    Files.writeString(
        cfgDir.resolve("parameters.csv"),
        "key,DEFAULT,FUEL\n"
            + "controllerProfile,ROBORIO_CANIVORE_2026,ROBORIO_CANIVORE_2026\n"
            + "maxLinearSpeedMps,4.5,4.2\n",
        StandardCharsets.UTF_8);
    Files.writeString(
        cfgDir.resolve("batteries.csv"),
        "batteryName,qrCode,purchaseYear,nominalRintMilliOhms,maxAllowedRintMilliOhms\n"
            + "2026-B01,QR1,2026,15.0,22.0\n",
        StandardCharsets.UTF_8);

    outBuf.reset();
    errBuf.reset();
    check(
        FluxFigMain.run(
                new String[] {"validate", cfgDir.toString()},
                new PrintStream(outBuf, true, StandardCharsets.UTF_8),
                new PrintStream(errBuf, true, StandardCharsets.UTF_8))
            == 0,
        "CLI validate must pass: " + errBuf.toString(StandardCharsets.UTF_8));

    outBuf.reset();
    check(
        FluxFigMain.run(
                new String[] {"sha256", cfgDir.toString()},
                new PrintStream(outBuf, true, StandardCharsets.UTF_8),
                new PrintStream(errBuf, true, StandardCharsets.UTF_8))
            == 0,
        "CLI sha256 must pass");
    check(outBuf.toString(StandardCharsets.UTF_8).trim().length() == 8, "CLI sha256 8 hex chars");

    outBuf.reset();
    check(
        FluxFigMain.run(
                new String[] {"get", cfgDir.toString(), "FUEL", "maxLinearSpeedMps"},
                new PrintStream(outBuf, true, StandardCharsets.UTF_8),
                new PrintStream(errBuf, true, StandardCharsets.UTF_8))
            == 0,
        "CLI get must pass");
    check(
        "4.2".equals(outBuf.toString(StandardCharsets.UTF_8).trim()),
        "CLI get FUEL maxLinearSpeedMps=4.2");

    outBuf.reset();
    check(
        FluxFigMain.run(
                new String[] {"tables", cfgDir.toString()},
                new PrintStream(outBuf, true, StandardCharsets.UTF_8),
                new PrintStream(errBuf, true, StandardCharsets.UTF_8))
            == 0,
        "CLI tables must pass");
    check(
        outBuf.toString(StandardCharsets.UTF_8).contains("batteries (1 rows)"),
        "CLI tables output");

    outBuf.reset();
    check(
        FluxFigMain.run(
                new String[] {"snapshot", cfgDir.toString(), "FUEL"},
                new PrintStream(outBuf, true, StandardCharsets.UTF_8),
                new PrintStream(errBuf, true, StandardCharsets.UTF_8))
            == 0,
        "CLI snapshot must pass");
    Path snapFile = createTempFile("fluxfig-cli-snap-", ".txt");
    Files.writeString(snapFile, outBuf.toString(StandardCharsets.UTF_8), StandardCharsets.UTF_8);

    outBuf.reset();
    check(
        FluxFigMain.run(
                new String[] {"release", cfgDir.toString(), "auto", "drive-team", "CLI release"},
                new PrintStream(outBuf, true, StandardCharsets.UTF_8),
                new PrintStream(errBuf, true, StandardCharsets.UTF_8))
            == 0,
        "CLI release must pass");

    Path promoteDir = createTempDir("fluxfig-cli-promote").resolve("new-sub");
    outBuf.reset();
    check(
        FluxFigMain.run(
                new String[] {
                  "promote", snapFile.toString(), promoteDir.toString(), "drive-team", "CLI promote"
                },
                new PrintStream(outBuf, true, StandardCharsets.UTF_8),
                new PrintStream(errBuf, true, StandardCharsets.UTF_8))
            == 0,
        "CLI promote must pass");
    check(
        Files.isRegularFile(promoteDir.resolve("releases.csv")),
        "CLI promote created releases.csv");
  }

  private static void testAllMainSourceFilesUnder800Lines() throws Exception {
    Path mainSrcDir = Path.of("src/main/java");
    check(Files.isDirectory(mainSrcDir), "Expected src/main/java directory under repository root");
    List<Path> javaFiles;
    try (Stream<Path> walk = Files.walk(mainSrcDir)) {
      javaFiles =
          walk.filter(Files::isRegularFile)
              .filter(p -> p.getFileName().toString().endsWith(".java"))
              .sorted()
              .toList();
    }
    check(!javaFiles.isEmpty(), "Expected Java source files in src/main/java");
    for (Path file : javaFiles) {
      check(
          !"FluxFigSheetSync.java".equals(file.getFileName().toString()),
          "PT-10: FluxFigSheetSync.java must be parked out of src/main/java");
      long lines;
      try (Stream<String> stream = Files.lines(file, StandardCharsets.UTF_8)) {
        lines = stream.count();
      }
      check(lines <= 800, "PT-17: " + file + " exceeds 800-line cap (" + lines + " lines)");
    }
  }
}
