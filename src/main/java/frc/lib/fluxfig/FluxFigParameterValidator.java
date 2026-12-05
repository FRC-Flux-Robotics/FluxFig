package frc.lib.fluxfig;

import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Optional;
import java.util.Set;

/**
 * Package-private parameter-table and runtime-override validator enforcing current caps, speed and
 * dimension bounds, exact integer {@code loopPeriodMs}, roboRIO {@code auxCanBus} discipline,
 * strict booleans, and required swerve parameters.
 */
final class FluxFigParameterValidator {

  private static final Set<String> PARAMETER_METADATA_COLUMNS =
      Set.of("type", "unit", "units", "description", "notes", "comment", "comments");

  private static final Set<String> POSITIVE_PHYSICAL_PARAM_KEYS =
      Set.of(
          "loopperiodsec",
          "odometryfrequencyhz",
          "drivegearratio",
          "turngearratio",
          "wheelradiusmeters",
          "trackwidthmeters",
          "wheelbasemeters",
          "swervecouplingratio",
          "joysticksensitivity",
          "rotationsensitivity",
          "brownoutshedthresholdvolts");

  private static final Set<String> BOOLEAN_PARAM_KEYS = Set.of("simulatemissingmechanisms");

  private static final List<String> REQUIRED_SWERVE_PARAMETER_KEYS =
      List.of(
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
          "driveSlipCurrentAmps");

  private static final Set<String> VALID_FIELD_PROFILES =
      Set.of("FULL_FIELD", "HALF_FIELD_BLUE", "HALF_FIELD_RED", "SHOP_5X3");

  private FluxFigParameterValidator() {}

  static boolean isParameterMetadataColumn(String colHeader) {
    return PARAMETER_METADATA_COLUMNS.contains(FluxFigCsvCodec.normalizeIdentifier(colHeader));
  }

  static void validateAllParameters(
      FluxFig fig,
      Map<String, List<String>> parameterHeaders,
      Map<String, Map<String, String>> parameterTable,
      Map<FluxFig.OverrideKey, String> runtimeOverrides,
      Map<String, List<Map<String, String>>> relationalTables,
      Set<String> allKnownProfiles,
      List<String> errors) {
    for (Map.Entry<String, Map<String, String>> paramEntry : parameterTable.entrySet()) {
      String key = paramEntry.getKey();
      boolean isBooleanParam = isBooleanParameterKey(key, paramEntry.getValue());
      for (Map.Entry<String, String> cellEntry : paramEntry.getValue().entrySet()) {
        if (isParameterMetadataColumn(cellEntry.getKey())) {
          continue;
        }
        validateParameterCell(
            fig,
            "parameters.csv",
            cellEntry.getKey(),
            key,
            cellEntry.getValue().trim(),
            isBooleanParam,
            errors);
      }
    }

    for (Map.Entry<FluxFig.OverrideKey, String> overrideEntry : runtimeOverrides.entrySet()) {
      String key = overrideEntry.getKey().key();
      Map<String, String> existingCells = parameterTable.get(fig.resolveCanonicalParameterKey(key));
      boolean isBooleanParam = isBooleanParameterKey(key, existingCells);
      validateParameterCell(
          fig,
          "runtimeOverrides",
          overrideEntry.getKey().profile(),
          key,
          overrideEntry.getValue().trim(),
          isBooleanParam,
          errors);
    }

    validateRequiredSwerveParameters(
        fig, parameterHeaders, parameterTable, relationalTables, allKnownProfiles, errors);
  }

  private static void validateRequiredSwerveParameters(
      FluxFig fig,
      Map<String, List<String>> parameterHeaders,
      Map<String, Map<String, String>> parameterTable,
      Map<String, List<Map<String, String>>> relationalTables,
      Set<String> allKnownProfiles,
      List<String> errors) {
    Set<String> reportedMissing = new LinkedHashSet<>();

    if (relationalTables.containsKey("swerve_modules")) {
      Set<String> swerveRobots = new LinkedHashSet<>();
      for (Map<String, String> row : fig.getTable("swerve_modules")) {
        String robot =
            FluxFigCsvCodec.normalizeProfileHeader(
                FluxFigCsvCodec.findCellByColumnNameOrDefault(row, "robot", ""));
        if (!robot.isEmpty()) {
          swerveRobots.add(robot);
        }
      }
      Set<String> swerveProfiles = new LinkedHashSet<>(swerveRobots);
      for (String prof : allKnownProfiles) {
        if (prof.contains(":")) {
          String base = prof.substring(0, prof.indexOf(':'));
          if (swerveRobots.stream().anyMatch(r -> r.equalsIgnoreCase(base))) {
            swerveProfiles.add(prof);
          }
        }
      }
      for (String prof : swerveProfiles) {
        for (String key : REQUIRED_SWERVE_PARAMETER_KEYS) {
          Optional<String> resolved = fig.resolveEffectiveParameter(prof, key);
          if (resolved.isEmpty() || resolved.get().isBlank()) {
            String dedup = prof.toLowerCase(Locale.ROOT) + "|" + key.toLowerCase(Locale.ROOT);
            if (reportedMissing.add(dedup)) {
              errors.add(
                  "parameters.csv ["
                      + prof
                      + "."
                      + key
                      + "]: missing required swerve parameter (blank in profile and DEFAULT)");
            }
          }
        }
      }
    }

    Set<String> parameterProfiles = new LinkedHashSet<>();
    for (List<String> headers : parameterHeaders.values()) {
      for (String header : headers) {
        if (!isParameterMetadataColumn(header) && !"DEFAULT".equalsIgnoreCase(header)) {
          parameterProfiles.add(header);
        }
      }
    }
    for (String key : REQUIRED_SWERVE_PARAMETER_KEYS) {
      String canonical = fig.resolveCanonicalParameterKey(key);
      if (!parameterTable.containsKey(canonical)) {
        continue;
      }
      for (String prof : parameterProfiles) {
        Optional<String> resolved = fig.resolveEffectiveParameter(prof, key);
        if (resolved.isEmpty() || resolved.get().isBlank()) {
          String dedup = prof.toLowerCase(Locale.ROOT) + "|" + key.toLowerCase(Locale.ROOT);
          if (reportedMissing.add(dedup)) {
            errors.add(
                "parameters.csv ["
                    + prof
                    + "."
                    + key
                    + "]: missing required swerve parameter (blank in profile and DEFAULT)");
          }
        }
      }
    }
  }

  private static boolean isBooleanParameterKey(String key, Map<String, String> cells) {
    String norm = FluxFigCsvCodec.normalizeIdentifier(key);
    if (BOOLEAN_PARAM_KEYS.contains(norm)
        || norm.startsWith("invert")
        || norm.endsWith("inverted")
        || norm.startsWith("enable")
        || norm.endsWith("enabled")
        || norm.startsWith("simulate")) {
      return true;
    }
    if (cells != null) {
      for (Map.Entry<String, String> entry : cells.entrySet()) {
        if (isParameterMetadataColumn(entry.getKey())) {
          continue;
        }
        String v = entry.getValue().trim();
        if ("true".equalsIgnoreCase(v) || "false".equalsIgnoreCase(v)) {
          return true;
        }
      }
    }
    return false;
  }

  static void validateParameterCell(
      FluxFig fig,
      String sourceLabel,
      String prof,
      String key,
      String val,
      boolean expectBoolean,
      List<String> errors) {
    String keyNorm = FluxFigCsvCodec.normalizeIdentifier(key);
    if (isNonFiniteLiteral(val)) {
      errors.add(sourceLabel + " [" + prof + "." + key + "] non-finite numeric value: " + val);
      return;
    }
    if (FluxFigValidator.isForbiddenOddSystemCoreCanBus(val)) {
      errors.add(
          sourceLabel
              + " ["
              + prof
              + "."
              + key
              + "] uses forbidden odd SystemCore SPI-shared CAN bus "
              + val);
    }
    if (keyNorm.endsWith("canbus") && val.startsWith("$")) {
      errors.add(
          sourceLabel
              + " ["
              + prof
              + "."
              + key
              + "] unresolved/recursive CAN bus reference: "
              + val);
    }

    if ("auxcanbus".equals(keyNorm)) {
      validateAuxCanBus(fig, sourceLabel, prof, key, val, errors);
    } else if (keyNorm.endsWith("statorlimitamps") || keyNorm.endsWith("slipcurrentamps")) {
      validateCurrentCap(sourceLabel, prof, key, val, 60.0, "60A stator/slip cap", errors);
    } else if (keyNorm.endsWith("supplylimitamps")) {
      validateCurrentCap(sourceLabel, prof, key, val, 40.0, "40A supply cap", errors);
    } else if ("loopperiodms".equals(keyNorm)) {
      validateLoopPeriodMs(sourceLabel, prof, key, val, errors);
    } else if ("maxlinearspeedmps".equals(keyNorm)) {
      validateBoundedDouble(sourceLabel, prof, key, val, 0.25, 6.0, "m/s", errors);
    } else if ("maxangularspeedradpersec".equals(keyNorm)) {
      validateBoundedDouble(sourceLabel, prof, key, val, 0.5, 12.0, "rad/s", errors);
    } else if ("shoplengthmeters".equals(keyNorm)
        || "shopwidthmeters".equals(keyNorm)
        || "fieldlengthmeters".equals(keyNorm)
        || "fieldwidthmeters".equals(keyNorm)) {
      validateStrictlyGreaterThanOne(sourceLabel, prof, key, val, errors);
    } else if (POSITIVE_PHYSICAL_PARAM_KEYS.contains(keyNorm)) {
      validatePositivePhysicalParam(sourceLabel, prof, key, keyNorm, val, errors);
    } else if ("pigeonid".equals(keyNorm)) {
      validatePigeonId(sourceLabel, prof, key, val, errors);
    } else if ("fieldprofile".equals(keyNorm)) {
      if (!val.isEmpty() && !VALID_FIELD_PROFILES.contains(val)) {
        errors.add(
            sourceLabel
                + " ["
                + prof
                + "."
                + key
                + "] invalid fieldProfile '"
                + val
                + "' (expected FULL_FIELD, HALF_FIELD_BLUE, HALF_FIELD_RED, or SHOP_5X3)");
      }
    } else if (expectBoolean) {
      if (!"true".equalsIgnoreCase(val) && !"false".equalsIgnoreCase(val)) {
        errors.add(
            sourceLabel
                + " ["
                + prof
                + "."
                + key
                + "] invalid boolean '"
                + val
                + "' (expected 'true' or 'false')");
      }
    }
  }

  private static void validateAuxCanBus(
      FluxFig fig, String sourceLabel, String prof, String key, String val, List<String> errors) {
    if (val.isEmpty()
        || FluxFigValidator.isForbiddenOddSystemCoreCanBus(val)
        || val.startsWith("$")) {
      return;
    }
    String controller =
        fig != null ? fig.resolveEffectiveParameter(prof, "controllerProfile").orElse("") : "";
    String upperCtrl = controller.toUpperCase(Locale.ROOT);
    boolean isRoboRio =
        upperCtrl.contains("ROBORIO") || prof.toLowerCase(Locale.ROOT).contains("roborio");
    boolean isSystemCore = upperCtrl.contains("SYSTEMCORE");
    if (isRoboRio) {
      if (!"rio".equalsIgnoreCase(val)) {
        errors.add(
            sourceLabel
                + " ["
                + prof
                + "."
                + key
                + "] invalid auxCanBus '"
                + val
                + "' on roboRIO profile (expected 'rio')");
      }
    } else if (isSystemCore) {
      if (!"can_s4".equalsIgnoreCase(val) && !"rio".equalsIgnoreCase(val)) {
        errors.add(
            sourceLabel
                + " ["
                + prof
                + "."
                + key
                + "] invalid auxCanBus '"
                + val
                + "' on SystemCore profile (expected 'can_s4' or 'rio')");
      }
    } else if (!"rio".equalsIgnoreCase(val) && !"can_s4".equalsIgnoreCase(val)) {
      errors.add(
          sourceLabel
              + " ["
              + prof
              + "."
              + key
              + "] invalid auxCanBus '"
              + val
              + "' (expected 'rio' or 'can_s4')");
    }
  }

  private static void validateCurrentCap(
      String sourceLabel,
      String prof,
      String key,
      String val,
      double maxAmps,
      String capLabel,
      List<String> errors) {
    try {
      double amps = Double.parseDouble(val);
      if (!Double.isFinite(amps) || amps <= 0.0 || amps > maxAmps) {
        errors.add(
            sourceLabel + " [" + prof + "." + key + "] exceeds " + capLabel + " (" + amps + "A)");
      }
    } catch (NumberFormatException e) {
      errors.add(sourceLabel + " [" + prof + "." + key + "] invalid numeric current: " + val);
    }
  }

  private static void validateLoopPeriodMs(
      String sourceLabel, String prof, String key, String val, List<String> errors) {
    try {
      int periodMs = Integer.parseInt(val);
      if (periodMs <= 0 || periodMs > 100) {
        errors.add(
            sourceLabel
                + " ["
                + prof
                + "."
                + key
                + "] loopPeriodMs must be an integer in [1, 100] (got "
                + periodMs
                + ")");
      }
    } catch (NumberFormatException e) {
      errors.add(
          sourceLabel
              + " ["
              + prof
              + "."
              + key
              + "] loopPeriodMs must be an exact positive integer in [1, 100] (got '"
              + val
              + "')");
    }
  }

  private static void validateBoundedDouble(
      String sourceLabel,
      String prof,
      String key,
      String val,
      double min,
      double max,
      String unit,
      List<String> errors) {
    try {
      double d = Double.parseDouble(val);
      if (!Double.isFinite(d) || d < min || d > max) {
        errors.add(
            sourceLabel
                + " ["
                + prof
                + "."
                + key
                + "] must be finite in ["
                + min
                + ", "
                + max
                + "] "
                + unit
                + " (got "
                + val
                + ")");
      }
    } catch (NumberFormatException e) {
      errors.add(sourceLabel + " [" + prof + "." + key + "] invalid physical constant: " + val);
    }
  }

  private static void validateStrictlyGreaterThanOne(
      String sourceLabel, String prof, String key, String val, List<String> errors) {
    try {
      double d = Double.parseDouble(val);
      if (!Double.isFinite(d) || d <= 1.0) {
        errors.add(
            sourceLabel
                + " ["
                + prof
                + "."
                + key
                + "] dimension must be finite and > 1.0 meters (got "
                + val
                + ")");
      }
    } catch (NumberFormatException e) {
      errors.add(sourceLabel + " [" + prof + "." + key + "] invalid dimension meters: " + val);
    }
  }

  private static void validatePositivePhysicalParam(
      String sourceLabel,
      String prof,
      String key,
      String keyNorm,
      String val,
      List<String> errors) {
    try {
      double d = Double.parseDouble(val);
      if (!Double.isFinite(d) || d <= 0.0) {
        errors.add(
            sourceLabel
                + " ["
                + prof
                + "."
                + key
                + "] physical constant must be finite and > 0.0 (got "
                + val
                + ")");
      } else if (("joysticksensitivity".equals(keyNorm) || "rotationsensitivity".equals(keyNorm))
          && d > 1.0) {
        errors.add(
            sourceLabel
                + " ["
                + prof
                + "."
                + key
                + "] sensitivity scale must be in (0.0, 1.0] (got "
                + val
                + ")");
      } else if ("odometryfrequencyhz".equals(keyNorm) && (d < 20.0 || d > 250.0)) {
        errors.add(
            sourceLabel
                + " ["
                + prof
                + "."
                + key
                + "] odometryFrequencyHz must be in [20.0, 250.0] (got "
                + val
                + ")");
      }
    } catch (NumberFormatException e) {
      errors.add(sourceLabel + " [" + prof + "." + key + "] invalid physical constant: " + val);
    }
  }

  private static void validatePigeonId(
      String sourceLabel, String prof, String key, String val, List<String> errors) {
    try {
      int id = Integer.parseInt(val);
      if (id < 0 || id > 62) {
        errors.add(
            sourceLabel
                + " ["
                + prof
                + "."
                + key
                + "] pigeonId must be in [0, 62] (got "
                + id
                + ")");
      }
    } catch (NumberFormatException e) {
      errors.add(sourceLabel + " [" + prof + "." + key + "] invalid pigeonId integer: " + val);
    }
  }

  static boolean isNonFiniteLiteral(String s) {
    return "nan".equalsIgnoreCase(s)
        || "infinity".equalsIgnoreCase(s)
        || "-infinity".equalsIgnoreCase(s)
        || "+infinity".equalsIgnoreCase(s);
  }
}
