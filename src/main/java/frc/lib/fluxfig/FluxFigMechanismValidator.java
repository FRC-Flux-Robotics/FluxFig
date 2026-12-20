package frc.lib.fluxfig;

import frc.lib.fluxfig.FluxFig.MechanismSpec;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Optional;
import java.util.Set;

/**
 * Package-private validator for {@code mechanisms.csv}, {@code swerve_modules.csv}, CAN bus
 * remapping collisions, and Pigeon2 IMU CAN ID collisions.
 */
final class FluxFigMechanismValidator {

  private static final Set<String> VALID_GRAVITY_TYPES =
      Set.of("none", "elevatorstatic", "armcosine");

  private static final Set<String> VALID_SWERVE_CORNERS = Set.of("FL", "FR", "BL", "BR");

  private FluxFigMechanismValidator() {}

  static void validateMechanisms(
      FluxFig fig,
      Set<String> allKnownProfiles,
      List<MechanismSpec> allMechanismRows,
      List<String> errors) {
    Set<String> seenMechanismKeys = new LinkedHashSet<>();
    Set<String> seenCanIds = new LinkedHashSet<>();
    Set<String> reportedUnresolvedBusRefs = new LinkedHashSet<>();

    for (MechanismSpec spec : allMechanismRows) {
      String id = spec.robot() + ":" + spec.mechanism();
      if (!seenMechanismKeys.add(id)) {
        errors.add(
            "Duplicate mechanism definition on robot " + spec.robot() + ": " + spec.mechanism());
      }
      if (spec.motorId() < 0 || spec.motorId() > 62) {
        errors.add(id + " motorId must be in [0, 62] (got " + spec.motorId() + ")");
      }
      if (spec.followerMotorId() != -1
          && (spec.followerMotorId() < 0 || spec.followerMotorId() > 62)) {
        errors.add(
            id + " followerMotorId must be -1 or in [0, 62] (got " + spec.followerMotorId() + ")");
      }
      if (spec.followerMotorId() >= 0 && spec.followerMotorId() == spec.motorId()) {
        errors.add(
            id
                + " followerMotorId ("
                + spec.followerMotorId()
                + ") cannot equal leader motorId ("
                + spec.motorId()
                + ")");
      }
      if (!Double.isFinite(spec.gearRatio()) || spec.gearRatio() <= 0.0) {
        errors.add(id + " gearRatio must be > 0.0 (got " + spec.gearRatio() + ")");
      }
      if (!Double.isFinite(spec.moiKgM2()) || spec.moiKgM2() < 0.0) {
        errors.add(id + " moiKgM2 must be finite and >= 0.0 (got " + spec.moiKgM2() + ")");
      }
      if (!Double.isFinite(spec.kP())
          || !Double.isFinite(spec.kI())
          || !Double.isFinite(spec.kD())
          || !Double.isFinite(spec.kS())
          || !Double.isFinite(spec.kV())
          || !Double.isFinite(spec.kA())
          || !Double.isFinite(spec.kG())) {
        errors.add(id + " has non-finite PID/FF gains (kP..kG must be finite)");
      } else if (spec.kP() < 0.0
          || spec.kI() < 0.0
          || spec.kD() < 0.0
          || spec.kS() < 0.0
          || spec.kV() < 0.0
          || spec.kA() < 0.0) {
        errors.add(id + " has negative PID/FF gains (kP, kI, kD, kS, kV, kA must be >= 0.0)");
      }
      if (!VALID_GRAVITY_TYPES.contains(FluxFigCsvCodec.normalizeIdentifier(spec.gravityType()))) {
        errors.add(
            id
                + " has invalid gravityType '"
                + spec.gravityType()
                + "' (expected NONE, ELEVATOR_STATIC, or ARM_COSINE)");
      }
      if (!Double.isFinite(spec.statorLimitAmps())
          || spec.statorLimitAmps() <= 0.0
          || spec.statorLimitAmps() > 60.0
          || !Double.isFinite(spec.slipCurrentAmps())
          || spec.slipCurrentAmps() <= 0.0
          || spec.slipCurrentAmps() > 60.0) {
        errors.add(
            id
                + " stator/slip current limit must be in (0, 60] A ("
                + spec.statorLimitAmps()
                + "A / "
                + spec.slipCurrentAmps()
                + "A)");
      }
      if (!Double.isFinite(spec.supplyLimitAmps())
          || spec.supplyLimitAmps() <= 0.0
          || spec.supplyLimitAmps() > 40.0) {
        errors.add(
            id + " supply current limit must be in (0, 40] A (" + spec.supplyLimitAmps() + "A)");
      }
      if (!Double.isFinite(spec.minPosRot())
          || !Double.isFinite(spec.maxPosRot())
          || spec.minPosRot() > spec.maxPosRot()) {
        errors.add(
            id
                + " has inverted soft limits: minPosRot ("
                + spec.minPosRot()
                + ") > maxPosRot ("
                + spec.maxPosRot()
                + ")");
      }
      if (FluxFigValidator.isForbiddenOddSystemCoreCanBus(spec.canBus())) {
        errors.add(id + " uses forbidden odd SystemCore SPI-shared CAN bus " + spec.canBus());
      }
      if (spec.canBus() != null && spec.canBus().startsWith("$")) {
        checkUnresolvedBusReference(
            fig, spec.robot(), id, spec.canBus(), reportedUnresolvedBusRefs, errors);
      }
      String busKey = spec.robot() + "|" + spec.canBus() + "|" + spec.motorId();
      if (!seenCanIds.add(busKey)) {
        errors.add("Duplicate CAN ID on same robot/bus: " + busKey);
      }
      if (spec.followerMotorId() >= 0) {
        String followerKey = spec.robot() + "|" + spec.canBus() + "|" + spec.followerMotorId();
        if (!seenCanIds.add(followerKey)) {
          errors.add("Duplicate follower CAN ID on same robot/bus: " + followerKey);
        }
      }
    }

    validateResolvedCanBusCollisions(
        fig, allKnownProfiles, allMechanismRows, reportedUnresolvedBusRefs, errors);
    validatePigeonVsMechanismsCollisions(fig, allKnownProfiles, allMechanismRows, errors);
  }

  private static void validateResolvedCanBusCollisions(
      FluxFig fig,
      Set<String> allKnownProfiles,
      List<MechanismSpec> allMechanismRows,
      Set<String> reportedUnresolvedBusRefs,
      List<String> errors) {
    for (String prof : allKnownProfiles) {
      boolean hasDirectDefaultRows =
          "DEFAULT".equalsIgnoreCase(prof)
              && allMechanismRows.stream().anyMatch(m -> "DEFAULT".equalsIgnoreCase(m.robot()));
      if ("DEFAULT".equalsIgnoreCase(prof) && !hasDirectDefaultRows) {
        continue;
      }
      List<MechanismSpec> effectiveMechs =
          FluxFigValidator.effectiveMechanismsForProfile(allMechanismRows, prof);
      Map<String, String> resolvedBusIdsForProf = new LinkedHashMap<>();
      for (MechanismSpec spec : effectiveMechs) {
        String id = spec.robot() + ":" + spec.mechanism();
        if (spec.canBus() != null && spec.canBus().startsWith("$")) {
          checkUnresolvedBusReference(
              fig, prof, id, spec.canBus(), reportedUnresolvedBusRefs, errors);
        }
        String resolvedBus = fig.resolveEffectiveCanBus(prof, spec.canBus());
        if (FluxFigValidator.isForbiddenOddSystemCoreCanBus(resolvedBus)
            && !FluxFigValidator.isForbiddenOddSystemCoreCanBus(spec.canBus())) {
          errors.add(
              id
                  + " resolves to forbidden odd SystemCore CAN bus "
                  + resolvedBus
                  + " under profile "
                  + prof);
        }
        String rawLeaderKey = spec.robot() + "|" + spec.canBus() + "|" + spec.motorId();
        String normResolvedLeaderKey =
            prof.toLowerCase(Locale.ROOT)
                + "|"
                + resolvedBus.trim().toLowerCase(Locale.ROOT)
                + "|"
                + spec.motorId();
        String displayResolvedLeaderKey = prof + "|" + resolvedBus + "|" + spec.motorId();
        String firstRawLeaderKey =
            resolvedBusIdsForProf.putIfAbsent(normResolvedLeaderKey, rawLeaderKey);
        if (firstRawLeaderKey != null && !firstRawLeaderKey.equalsIgnoreCase(rawLeaderKey)) {
          errors.add(
              "Duplicate resolved CAN ID under profile "
                  + prof
                  + " after CAN bus remapping: "
                  + displayResolvedLeaderKey);
        }
        if (spec.followerMotorId() >= 0) {
          String rawFollowerKey = spec.robot() + "|" + spec.canBus() + "|" + spec.followerMotorId();
          String normResolvedFollowerKey =
              prof.toLowerCase(Locale.ROOT)
                  + "|"
                  + resolvedBus.trim().toLowerCase(Locale.ROOT)
                  + "|"
                  + spec.followerMotorId();
          String displayResolvedFollowerKey =
              prof + "|" + resolvedBus + "|" + spec.followerMotorId();
          String firstRawFollowerKey =
              resolvedBusIdsForProf.putIfAbsent(normResolvedFollowerKey, rawFollowerKey);
          if (firstRawFollowerKey != null
              && !firstRawFollowerKey.equalsIgnoreCase(rawFollowerKey)) {
            errors.add(
                "Duplicate resolved follower CAN ID under profile "
                    + prof
                    + " after CAN bus remapping: "
                    + displayResolvedFollowerKey);
          }
        }
      }
    }
  }

  private static void checkUnresolvedBusReference(
      FluxFig fig,
      String profile,
      String ownerLabel,
      String rawBus,
      Set<String> reportedKeys,
      List<String> errors) {
    String refKey = rawBus.substring(1).trim();
    Optional<String> resolved =
        refKey.isEmpty() ? Optional.empty() : fig.resolveEffectiveParameter(profile, refKey);
    if (resolved.isEmpty() || resolved.get().isBlank() || resolved.get().trim().startsWith("$")) {
      String dedupKey = ownerLabel + "|" + rawBus + "|" + profile;
      if (reportedKeys.add(dedupKey)) {
        errors.add(
            "Unresolved CAN bus reference '"
                + rawBus
                + "' for "
                + ownerLabel
                + " under profile "
                + profile);
      }
    }
  }

  private static void validatePigeonVsMechanismsCollisions(
      FluxFig fig,
      Set<String> allKnownProfiles,
      List<MechanismSpec> allMechanismRows,
      List<String> errors) {
    for (String prof : allKnownProfiles) {
      if ("DEFAULT".equalsIgnoreCase(prof)) {
        continue;
      }
      Optional<Integer> pigeonIdOpt =
          FluxFigValidator.resolveValidCanIdParam(fig, prof, "pigeonId");
      Optional<String> swerveBusOpt = FluxFigValidator.resolveEffectiveSwerveCanBus(fig, prof);
      if (pigeonIdOpt.isEmpty() || swerveBusOpt.isEmpty()) {
        continue;
      }
      int pigeonId = pigeonIdOpt.get();
      String swerveBus = swerveBusOpt.get();
      for (MechanismSpec spec :
          FluxFigValidator.effectiveMechanismsForProfile(allMechanismRows, prof)) {
        if (FluxFigValidator.isSwerveTemplateMechanism(spec.mechanism())) {
          continue;
        }
        String resolvedBus = fig.resolveEffectiveCanBus(prof, spec.canBus());
        if (resolvedBus != null && resolvedBus.equalsIgnoreCase(swerveBus)) {
          if (spec.motorId() == pigeonId) {
            errors.add(
                "CAN ID collision under profile "
                    + prof
                    + " on bus '"
                    + swerveBus
                    + "': mechanism "
                    + spec.mechanism()
                    + " motorId="
                    + spec.motorId()
                    + " collides with pigeonId="
                    + pigeonId);
          }
          if (spec.followerMotorId() >= 0 && spec.followerMotorId() == pigeonId) {
            errors.add(
                "CAN ID collision under profile "
                    + prof
                    + " on bus '"
                    + swerveBus
                    + "': mechanism "
                    + spec.mechanism()
                    + " followerMotorId="
                    + spec.followerMotorId()
                    + " collides with pigeonId="
                    + pigeonId);
          }
        }
      }
    }
  }

  static void validateSwerveModulesTable(
      FluxFig fig,
      boolean hasMechanismsTable,
      Set<String> allKnownProfiles,
      List<MechanismSpec> allMechanismRows,
      List<Map<String, String>> rows,
      List<String> errors) {
    if (rows.isEmpty()) {
      return;
    }
    Map<String, Set<String>> cornersByRobot = new LinkedHashMap<>();
    Map<String, Map<Integer, String>> canIdsByRobot = new LinkedHashMap<>();

    for (int i = 0; i < rows.size(); i++) {
      int rowNum = i + 1;
      Map<String, String> row = rows.get(i);
      String robot =
          FluxFigCsvCodec.normalizeProfileHeader(
              FluxFigCsvCodec.findCellByColumnNameOrDefault(row, "robot", ""));
      String cornerRaw = FluxFigCsvCodec.findCellByColumnNameOrDefault(row, "corner", "").trim();
      String cornerUpper = cornerRaw.toUpperCase(Locale.ROOT);
      if (robot.isEmpty()) {
        errors.add("swerve_modules.csv [row " + rowNum + "]: missing robot name");
        continue;
      }
      if (!VALID_SWERVE_CORNERS.contains(cornerUpper)) {
        errors.add(
            "swerve_modules.csv [row "
                + rowNum
                + ", robot "
                + robot
                + "]: invalid corner '"
                + cornerRaw
                + "' (expected FL, FR, BL, or BR)");
      } else if (!cornersByRobot
          .computeIfAbsent(robot, k -> new LinkedHashSet<>())
          .add(cornerUpper)) {
        errors.add(
            "swerve_modules.csv [row "
                + rowNum
                + ", robot "
                + robot
                + "]: duplicate swerve corner '"
                + cornerUpper
                + "'");
      }

      Map<Integer, String> robotCanIds =
          canIdsByRobot.computeIfAbsent(robot, k -> new LinkedHashMap<>());
      validateSwerveCanIdCell(row, rowNum, robot, cornerUpper, "driveMotorId", robotCanIds, errors);
      validateSwerveCanIdCell(row, rowNum, robot, cornerUpper, "turnMotorId", robotCanIds, errors);
      validateSwerveCanIdCell(row, rowNum, robot, cornerUpper, "cancoderId", robotCanIds, errors);

      String offsetRaw =
          FluxFigCsvCodec.findCellByColumnNameOrDefault(row, "encoderOffsetRot", "").trim();
      try {
        double offset = Double.parseDouble(offsetRaw);
        if (!Double.isFinite(offset) || offset < -1.0 || offset > 1.0) {
          errors.add(
              "swerve_modules.csv [row "
                  + rowNum
                  + ", "
                  + robot
                  + ":"
                  + cornerUpper
                  + "]: encoderOffsetRot must be finite in [-1.0, 1.0] (got '"
                  + offsetRaw
                  + "')");
        }
      } catch (NumberFormatException e) {
        errors.add(
            "swerve_modules.csv [row "
                + rowNum
                + ", col 'encoderOffsetRot']: invalid number '"
                + offsetRaw
                + "'");
      }

      FluxFigTableValidator.validateStrictBooleanCell(
          "swerve_modules.csv",
          rowNum,
          "invertDrive",
          FluxFigCsvCodec.findCellByColumnNameOrDefault(row, "invertDrive", "").trim(),
          errors);
      FluxFigTableValidator.validateStrictBooleanCell(
          "swerve_modules.csv",
          rowNum,
          "invertTurn",
          FluxFigCsvCodec.findCellByColumnNameOrDefault(row, "invertTurn", "").trim(),
          errors);
    }

    for (Map.Entry<String, Set<String>> entry : cornersByRobot.entrySet()) {
      String robot = entry.getKey();
      Set<String> corners = entry.getValue();
      for (String required : VALID_SWERVE_CORNERS) {
        if (!corners.contains(required)) {
          errors.add(
              "swerve_modules.csv [robot "
                  + robot
                  + "]: missing required swerve corner '"
                  + required
                  + "'");
        }
      }
      if (hasMechanismsTable && !fig.hasMechanismSpec(robot, "SwerveDriveFL")) {
        errors.add(
            "mechanisms.csv [robot "
                + robot
                + "]: missing required swerve drive template 'SwerveDriveFL'");
      }
    }

    validateSwerveCrossTableCollisions(
        fig, allKnownProfiles, allMechanismRows, canIdsByRobot, errors);
  }

  private static void validateSwerveCrossTableCollisions(
      FluxFig fig,
      Set<String> allKnownProfiles,
      List<MechanismSpec> allMechanismRows,
      Map<String, Map<Integer, String>> canIdsByRobot,
      List<String> errors) {
    for (Map.Entry<String, Map<Integer, String>> entry : canIdsByRobot.entrySet()) {
      String robot = entry.getKey();
      Map<Integer, String> swerveCanIds = entry.getValue();
      List<String> matchingProfiles = new ArrayList<>();
      matchingProfiles.add(robot);
      for (String prof : allKnownProfiles) {
        if (prof.contains(":")
            && prof.substring(0, prof.indexOf(':')).equalsIgnoreCase(robot)
            && !matchingProfiles.contains(prof)) {
          matchingProfiles.add(prof);
        }
      }

      for (String prof : matchingProfiles) {
        Optional<Integer> pigeonIdOpt =
            FluxFigValidator.resolveValidCanIdParam(fig, prof, "pigeonId");
        if (pigeonIdOpt.isPresent()) {
          int pigeonId = pigeonIdOpt.get();
          String swerveOwner = swerveCanIds.get(pigeonId);
          if (swerveOwner != null) {
            errors.add(
                "swerve_modules.csv ["
                    + prof
                    + "]: "
                    + swerveOwner
                    + " CAN ID "
                    + pigeonId
                    + " collides with pigeonId="
                    + pigeonId);
          }
        }

        Optional<String> swerveBusOpt = FluxFigValidator.resolveEffectiveSwerveCanBus(fig, prof);
        if (swerveBusOpt.isEmpty()) {
          continue;
        }
        String swerveBus = swerveBusOpt.get();
        for (MechanismSpec spec :
            FluxFigValidator.effectiveMechanismsForProfile(allMechanismRows, prof)) {
          if (FluxFigValidator.isSwerveTemplateMechanism(spec.mechanism())) {
            continue;
          }
          String resolvedBus = fig.resolveEffectiveCanBus(prof, spec.canBus());
          if (resolvedBus == null || !resolvedBus.equalsIgnoreCase(swerveBus)) {
            continue;
          }
          String leaderCollision = swerveCanIds.get(spec.motorId());
          if (leaderCollision != null) {
            errors.add(
                "Cross-table CAN ID collision under profile "
                    + prof
                    + " on bus '"
                    + swerveBus
                    + "': mechanisms.csv "
                    + spec.mechanism()
                    + " motorId="
                    + spec.motorId()
                    + " collides with swerve_modules.csv "
                    + leaderCollision);
          }
          if (spec.followerMotorId() >= 0) {
            String followerCollision = swerveCanIds.get(spec.followerMotorId());
            if (followerCollision != null) {
              errors.add(
                  "Cross-table CAN ID collision under profile "
                      + prof
                      + " on bus '"
                      + swerveBus
                      + "': mechanisms.csv "
                      + spec.mechanism()
                      + " followerMotorId="
                      + spec.followerMotorId()
                      + " collides with swerve_modules.csv "
                      + followerCollision);
            }
          }
        }
      }
    }
  }

  private static void validateSwerveCanIdCell(
      Map<String, String> row,
      int rowNum,
      String robot,
      String corner,
      String colName,
      Map<Integer, String> robotCanIds,
      List<String> errors) {
    String raw = FluxFigCsvCodec.findCellByColumnNameOrDefault(row, colName, "").trim();
    try {
      int canId = Integer.parseInt(raw);
      if (canId < 0 || canId > 62) {
        errors.add(
            "swerve_modules.csv [row "
                + rowNum
                + ", "
                + robot
                + ":"
                + corner
                + "]: "
                + colName
                + " must be in [0, 62] (got "
                + canId
                + ")");
        return;
      }
      String owner = corner + "." + colName;
      String existing = robotCanIds.putIfAbsent(canId, owner);
      if (existing != null) {
        errors.add(
            "swerve_modules.csv [row "
                + rowNum
                + ", robot "
                + robot
                + "]: duplicate CAN ID "
                + canId
                + " shared between "
                + existing
                + " and "
                + owner);
      }
    } catch (NumberFormatException e) {
      errors.add(
          "swerve_modules.csv [row "
              + rowNum
              + ", col '"
              + colName
              + "']: invalid integer '"
              + raw
              + "'");
    }
  }
}
