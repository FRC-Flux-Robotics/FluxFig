package frc.lib.fluxfig;

import frc.lib.fluxfig.FluxFig.AprilTagSpec;
import frc.lib.fluxfig.FluxFig.BatterySpec;
import frc.lib.fluxfig.FluxFig.CameraSpec;
import frc.lib.fluxfig.FluxFig.MechanismSpec;
import java.util.ArrayList;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.Set;

/**
 * Package-private hardware and configuration safety validator orchestrator ({@link
 * FluxFig#validateStrict()}) delegating parameter rules to {@link FluxFigParameterValidator} and
 * relational table rules to {@link FluxFigTableValidator}.
 */
final class FluxFigValidator {

  private FluxFigValidator() {}

  static List<String> validateStrict(
      FluxFig fig,
      Map<String, String> rawCsvFiles,
      List<String> parseErrors,
      Map<String, List<String>> parameterHeaders,
      Map<String, Map<String, String>> parameterTable,
      Map<FluxFig.OverrideKey, String> runtimeOverrides,
      Map<String, List<Map<String, String>>> relationalTables,
      Map<String, Class<? extends Record>> registeredTableSchemas,
      List<MechanismSpec> allMechanismRows,
      List<CameraSpec> cameraSpecs,
      List<BatterySpec> allBatteryRows,
      List<AprilTagSpec> aprilTagSpecs) {
    List<String> errors = new ArrayList<>();
    if (rawCsvFiles.isEmpty()) {
      errors.add("No CSV configuration files loaded");
      return errors;
    }
    errors.addAll(parseErrors);

    Set<String> allKnownProfiles =
        collectKnownProfiles(
            fig, parameterHeaders, relationalTables, allMechanismRows, cameraSpecs);

    FluxFigMechanismValidator.validateMechanisms(fig, allKnownProfiles, allMechanismRows, errors);
    FluxFigParameterValidator.validateAllParameters(
        fig,
        parameterHeaders,
        parameterTable,
        runtimeOverrides,
        relationalTables,
        allKnownProfiles,
        errors);

    if (relationalTables.containsKey("swerve_modules")) {
      FluxFigMechanismValidator.validateSwerveModulesTable(
          fig,
          rawCsvFiles.containsKey("mechanisms.csv") || !allMechanismRows.isEmpty(),
          allKnownProfiles,
          allMechanismRows,
          fig.getTable("swerve_modules"),
          errors);
    }
    if (relationalTables.containsKey("range_table")) {
      FluxFigTableValidator.validateRangeTable(fig.getTable("range_table"), errors);
    }
    FluxFigTableValidator.validateCameras(fig, cameraSpecs, errors);
    FluxFigTableValidator.validateBatteries(allBatteryRows, errors);
    if (relationalTables.containsKey("apriltags") || !aprilTagSpecs.isEmpty()) {
      FluxFigTableValidator.validateAprilTags(aprilTagSpecs, errors);
    }
    FluxFigTableValidator.validateCustomRelationalTables(
        fig, relationalTables, registeredTableSchemas, errors);

    return errors;
  }

  private static Set<String> collectKnownProfiles(
      FluxFig fig,
      Map<String, List<String>> parameterHeaders,
      Map<String, List<Map<String, String>>> relationalTables,
      List<MechanismSpec> allMechanismRows,
      List<CameraSpec> cameraSpecs) {
    Set<String> allKnownProfiles = new LinkedHashSet<>();
    for (List<String> headerList : parameterHeaders.values()) {
      for (String header : headerList) {
        if (!FluxFigParameterValidator.isParameterMetadataColumn(header)) {
          allKnownProfiles.add(header);
        }
      }
    }
    for (MechanismSpec spec : allMechanismRows) {
      if (spec.robot() != null && !spec.robot().isBlank()) {
        allKnownProfiles.add(spec.robot());
      }
    }
    for (CameraSpec cam : cameraSpecs) {
      if (cam.robot() != null && !cam.robot().isBlank()) {
        allKnownProfiles.add(cam.robot());
      }
    }
    if (relationalTables.containsKey("swerve_modules")) {
      for (Map<String, String> row : fig.getTable("swerve_modules")) {
        String r =
            FluxFigCsvCodec.normalizeProfileHeader(
                FluxFigCsvCodec.findCellByColumnNameOrDefault(row, "robot", ""));
        if (!r.isEmpty()) {
          allKnownProfiles.add(r);
        }
      }
    }
    return allKnownProfiles;
  }

  static List<MechanismSpec> effectiveMechanismsForProfile(
      List<MechanismSpec> allMechanismRows, String profile) {
    String baseRobot = profile.contains(":") ? profile.substring(0, profile.indexOf(':')) : profile;
    boolean isOverlay = profile.contains(":");
    Set<String> overlayMechanismNames = new LinkedHashSet<>();
    if (isOverlay) {
      for (MechanismSpec spec : allMechanismRows) {
        if (spec.robot().equalsIgnoreCase(profile)) {
          overlayMechanismNames.add(FluxFigCsvCodec.normalizeIdentifier(spec.mechanism()));
        }
      }
    }
    List<MechanismSpec> effective = new ArrayList<>();
    for (MechanismSpec spec : allMechanismRows) {
      if (spec.robot().equalsIgnoreCase(profile)) {
        effective.add(spec);
      } else if (isOverlay
          && spec.robot().equalsIgnoreCase(baseRobot)
          && !overlayMechanismNames.contains(
              FluxFigCsvCodec.normalizeIdentifier(spec.mechanism()))) {
        effective.add(spec);
      }
    }
    return effective;
  }

  static Optional<Integer> resolveValidCanIdParam(FluxFig fig, String prof, String key) {
    Optional<String> rawOpt = fig.resolveEffectiveParameter(prof, key);
    if (rawOpt.isEmpty() || rawOpt.get().isBlank()) {
      return Optional.empty();
    }
    try {
      int id = Integer.parseInt(rawOpt.get().trim());
      return (id >= 0 && id <= 62) ? Optional.of(id) : Optional.empty();
    } catch (NumberFormatException e) {
      return Optional.empty();
    }
  }

  static Optional<String> resolveEffectiveSwerveCanBus(FluxFig fig, String prof) {
    Optional<String> raw =
        fig.resolveEffectiveParameter(prof, "swerveCanBus")
            .or(() -> fig.resolveEffectiveParameter(prof, "driveCanBus"));
    if (raw.isEmpty() || raw.get().isBlank()) {
      return Optional.empty();
    }
    String resolved = fig.resolveEffectiveCanBus(prof, raw.get().trim());
    return (resolved == null || resolved.isBlank()) ? Optional.empty() : Optional.of(resolved);
  }

  static boolean isSwerveTemplateMechanism(String mechanismName) {
    if (mechanismName == null) {
      return false;
    }
    return FluxFigCsvCodec.normalizeIdentifier(mechanismName).startsWith("swervedrive");
  }

  static boolean isForbiddenOddSystemCoreCanBus(String bus) {
    if (bus == null) {
      return false;
    }
    String norm = FluxFigCsvCodec.normalizeIdentifier(bus);
    return "cans1".equals(norm)
        || "cans3".equals(norm)
        || "can1".equals(norm)
        || "can3".equals(norm);
  }
}
