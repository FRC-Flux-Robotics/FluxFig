package frc.lib.fluxfig;

import frc.lib.fluxfig.FluxFig.AprilTagSpec;
import frc.lib.fluxfig.FluxFig.BatterySpec;
import frc.lib.fluxfig.FluxFig.CameraSpec;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;

/**
 * Package-private relational table validator covering {@code range_table.csv}, {@code cameras.csv},
 * {@code batteries.csv}, {@code apriltags.csv}, and custom season tables.
 */
final class FluxFigTableValidator {

  private static final Set<String> BUILT_IN_RELATIONAL_TABLES =
      Set.of("mechanisms", "cameras", "batteries", "releases", "apriltags");

  private static final double MAX_SAFE_RANGE_TABLE_SHOOTER_RPS = 45.0;

  private FluxFigTableValidator() {}

  static void validateRangeTable(List<Map<String, String>> rows, List<String> errors) {
    if (rows.isEmpty()) {
      return;
    }
    String profileCol = FluxFigRecordBinder.findProfileColumnHeader(rows.get(0));
    Map<String, Double> lastDistanceByProfile = new LinkedHashMap<>();

    for (int i = 0; i < rows.size(); i++) {
      int rowNum = i + 1;
      Map<String, String> row = rows.get(i);
      String profKey =
          profileCol != null
              ? FluxFigCsvCodec.normalizeProfileHeader(row.getOrDefault(profileCol, "*"))
              : "*";
      if (profKey.isEmpty()) {
        profKey = "*";
      }

      String distRaw = FluxFigCsvCodec.findCellByColumnName(row, "distanceMeters");
      if (distRaw != null && !distRaw.trim().isEmpty()) {
        try {
          double dist = Double.parseDouble(distRaw.trim());
          if (!Double.isFinite(dist) || dist <= 0.0) {
            errors.add(
                "range_table.csv [row "
                    + rowNum
                    + ", col 'distanceMeters']: must be finite and > 0.0 (got '"
                    + distRaw.trim()
                    + "')");
          } else {
            Double prev = lastDistanceByProfile.put(profKey, dist);
            if (prev != null && dist <= prev) {
              errors.add(
                  "range_table.csv [row "
                      + rowNum
                      + ", col 'distanceMeters']: distances must be strictly increasing ("
                      + dist
                      + " <= previous "
                      + prev
                      + ")");
            }
          }
        } catch (NumberFormatException ignored) {
        }
      } else if (distRaw != null) {
        errors.add(
            "range_table.csv [row "
                + rowNum
                + ", col 'distanceMeters']: missing required distanceMeters value");
      }

      String rpsRaw = FluxFigCsvCodec.findCellByColumnName(row, "shooterRps");
      if (rpsRaw != null && !rpsRaw.trim().isEmpty()) {
        try {
          double rps = Double.parseDouble(rpsRaw.trim());
          if (!Double.isFinite(rps) || rps <= 0.0 || rps > MAX_SAFE_RANGE_TABLE_SHOOTER_RPS) {
            errors.add(
                "range_table.csv [row "
                    + rowNum
                    + ", col 'shooterRps']: must be in (0, "
                    + MAX_SAFE_RANGE_TABLE_SHOOTER_RPS
                    + "] RPS (got "
                    + rpsRaw.trim()
                    + ")");
          }
        } catch (NumberFormatException ignored) {
        }
      } else if (rpsRaw != null) {
        errors.add(
            "range_table.csv [row "
                + rowNum
                + ", col 'shooterRps']: missing required shooterRps value");
      }

      String hoodRaw = FluxFigCsvCodec.findCellByColumnName(row, "hoodRotations");
      String hoodColName = "hoodRotations";
      if (hoodRaw == null) {
        hoodRaw = FluxFigCsvCodec.findCellByColumnName(row, "hoodRot");
        hoodColName = "hoodRot";
      }
      if (hoodRaw != null && !hoodRaw.trim().isEmpty()) {
        try {
          double hood = Double.parseDouble(hoodRaw.trim());
          if (!Double.isFinite(hood) || hood < 0.0) {
            errors.add(
                "range_table.csv [row "
                    + rowNum
                    + ", col '"
                    + hoodColName
                    + "']: must be finite and >= 0.0 (got "
                    + hoodRaw.trim()
                    + ")");
          }
        } catch (NumberFormatException ignored) {
        }
      } else if (hoodRaw != null) {
        errors.add(
            "range_table.csv [row "
                + rowNum
                + ", col '"
                + hoodColName
                + "']: missing required "
                + hoodColName
                + " value");
      }

      String tofRaw = FluxFigCsvCodec.findCellByColumnName(row, "timeOfFlightSec");
      String tofColName = "timeOfFlightSec";
      if (tofRaw == null) {
        tofRaw = FluxFigCsvCodec.findCellByColumnName(row, "timeOfFlightSeconds");
        tofColName = "timeOfFlightSeconds";
      }
      if (tofRaw != null && !tofRaw.trim().isEmpty()) {
        try {
          double tof = Double.parseDouble(tofRaw.trim());
          if (!Double.isFinite(tof) || tof <= 0.0) {
            errors.add(
                "range_table.csv [row "
                    + rowNum
                    + ", col '"
                    + tofColName
                    + "']: must be finite and > 0.0 (got "
                    + tofRaw.trim()
                    + ")");
          }
        } catch (NumberFormatException ignored) {
        }
      } else if (tofRaw != null) {
        errors.add(
            "range_table.csv [row "
                + rowNum
                + ", col '"
                + tofColName
                + "']: missing required "
                + tofColName
                + " value");
      }
    }
  }

  static void validateCameras(FluxFig fig, List<CameraSpec> cameraSpecs, List<String> errors) {
    Set<String> seenCameraNames = new LinkedHashSet<>();
    Set<String> seenCameraPorts = new LinkedHashSet<>();
    for (CameraSpec cam : cameraSpecs) {
      String camId = cam.robot() + ":" + cam.cameraName();
      if (!seenCameraNames.add(cam.robot() + "|" + cam.cameraName())) {
        errors.add("Duplicate cameraName on robot " + cam.robot() + ": " + cam.cameraName());
      }
      if (!seenCameraPorts.add(cam.robot() + "|" + cam.portIndex())) {
        errors.add("Duplicate camera portIndex on robot " + cam.robot() + ": " + cam.portIndex());
      }
      String controller =
          fig.resolveEffectiveParameter(cam.robot(), "controllerProfile").orElse("");
      boolean isSystemCore = controller.toUpperCase(Locale.ROOT).contains("SYSTEMCORE");
      if (cam.portIndex() < 0 || (isSystemCore && cam.portIndex() > 3)) {
        errors.add(
            camId
                + " has invalid portIndex "
                + cam.portIndex()
                + (isSystemCore ? " (SystemCore requires USB portIndex in [0, 3])" : ""));
      }
      if (!Double.isFinite(cam.xMeters())
          || !Double.isFinite(cam.yMeters())
          || !Double.isFinite(cam.zMeters())
          || !Double.isFinite(cam.rollDeg())
          || !Double.isFinite(cam.pitchDeg())
          || !Double.isFinite(cam.yawDeg())) {
        errors.add(camId + " has non-finite 6-DOF camera transform values");
      }
      if (!Double.isFinite(cam.stdDevScalar()) || cam.stdDevScalar() <= 0.0) {
        errors.add(camId + " has non-positive stdDevScalar: " + cam.stdDevScalar());
      }
    }
  }

  static void validateBatteries(List<BatterySpec> allBatteryRows, List<String> errors) {
    Set<String> seenBatteryNames = new LinkedHashSet<>();
    Set<String> seenBatteryQrCodes = new LinkedHashSet<>();
    for (BatterySpec bat : allBatteryRows) {
      if (!seenBatteryNames.add(bat.batteryName())) {
        errors.add("Duplicate batteryName in batteries.csv: " + bat.batteryName());
      }
      if (!bat.qrCode().isEmpty() && !seenBatteryQrCodes.add(bat.qrCode())) {
        errors.add("Duplicate qrCode in batteries.csv: " + bat.qrCode());
      }
      if (!Double.isFinite(bat.nominalRintMilliOhms())
          || bat.nominalRintMilliOhms() <= 0.0
          || !Double.isFinite(bat.maxAllowedRintMilliOhms())
          || bat.maxAllowedRintMilliOhms() <= 0.0
          || bat.nominalRintMilliOhms() > bat.maxAllowedRintMilliOhms()) {
        errors.add(
            "Invalid R_int thresholds in batteries.csv for "
                + bat.batteryName()
                + ": nominal="
                + bat.nominalRintMilliOhms()
                + " mOhm, maxAllowed="
                + bat.maxAllowedRintMilliOhms()
                + " mOhm");
      }
    }
  }

  static void validateAprilTags(List<AprilTagSpec> aprilTagSpecs, List<String> errors) {
    Set<Integer> seenTagIds = new LinkedHashSet<>();
    for (AprilTagSpec tag : aprilTagSpecs) {
      if (tag.id() < 0) {
        errors.add("apriltags.csv: AprilTag id must be >= 0 (got " + tag.id() + ")");
      } else if (!seenTagIds.add(tag.id())) {
        errors.add("Duplicate AprilTag id in apriltags.csv: " + tag.id());
      }
      if (!Double.isFinite(tag.xMeters())
          || !Double.isFinite(tag.yMeters())
          || !Double.isFinite(tag.zMeters())
          || !Double.isFinite(tag.rollDeg())
          || !Double.isFinite(tag.pitchDeg())
          || !Double.isFinite(tag.yawDeg())) {
        errors.add("apriltags.csv [id " + tag.id() + "]: non-finite pose coordinates/angles");
      }
      if (!Double.isFinite(tag.zMeters()) || tag.zMeters() < -0.5 || tag.zMeters() > 5.0) {
        errors.add(
            "apriltags.csv [id "
                + tag.id()
                + "]: zMeters must be in [-0.5, 5.0] (got "
                + tag.zMeters()
                + ")");
      }
    }
  }

  static void validateCustomRelationalTables(
      FluxFig fig,
      Map<String, List<Map<String, String>>> relationalTables,
      Map<String, Class<? extends Record>> registeredTableSchemas,
      List<String> errors) {
    for (String tableName : relationalTables.keySet()) {
      String cleanTable = tableName.toLowerCase(Locale.ROOT);
      if (BUILT_IN_RELATIONAL_TABLES.contains(cleanTable)) {
        continue;
      }
      List<Map<String, String>> effectiveRows = fig.getTable(cleanTable);
      Class<? extends Record> schema = registeredTableSchemas.get(cleanTable);
      if (schema != null) {
        FluxFigRecordBinder.bindRowsToRecord(
            cleanTable + ".csv", effectiveRows, schema, true, errors);
      }
      validateCustomRelationalTableCells(fig, cleanTable + ".csv", effectiveRows, errors);
    }
  }

  static void validateStrictBooleanCell(
      String tableLabel, int rowNum, String col, String rawVal, List<String> errors) {
    if (!"true".equalsIgnoreCase(rawVal) && !"false".equalsIgnoreCase(rawVal)) {
      errors.add(
          tableLabel
              + " [row "
              + rowNum
              + ", col '"
              + col
              + "']: invalid boolean '"
              + rawVal
              + "' (expected 'true' or 'false')");
    }
  }

  private static void validateCustomRelationalTableCells(
      FluxFig fig, String tableLabel, List<Map<String, String>> rows, List<String> errors) {
    if (rows.isEmpty()) {
      return;
    }
    boolean isSwerveTable = "swerve_modules.csv".equalsIgnoreCase(tableLabel);
    Set<String> headers = rows.get(0).keySet();
    for (String col : headers) {
      boolean looksNumeric = isNumericTypedColumnHeader(col);
      boolean looksBoolean = !isSwerveTable && isBooleanTypedColumnHeader(col);
      boolean anyBaseNumeric = false;
      if (!looksNumeric && !looksBoolean) {
        for (Map<String, String> row : rows) {
          String v = row.getOrDefault(col, "").trim();
          if (!v.isEmpty() && isFiniteDoubleLiteral(v)) {
            anyBaseNumeric = true;
            break;
          }
        }
      }
      for (int r = 0; r < rows.size(); r++) {
        int rowNum = r + 1;
        Map<String, String> row = rows.get(r);
        String rawVal = row.getOrDefault(col, "").trim();
        if (rawVal.isEmpty()) {
          continue;
        }
        if (!isSwerveTable) {
          FluxFigParameterValidator.validateParameterCell(
              fig, tableLabel, "row " + rowNum, col, rawVal, looksBoolean, errors);
        }
        if (looksNumeric || (anyBaseNumeric && startsWithNumericOrInvalidToken(rawVal))) {
          if (!isFiniteDoubleLiteral(rawVal) && !isSwerveTable) {
            errors.add(
                tableLabel
                    + " [row "
                    + rowNum
                    + ", col '"
                    + col
                    + "']: invalid number '"
                    + rawVal
                    + "'");
          }
        }
      }
    }
  }

  private static boolean isBooleanTypedColumnHeader(String col) {
    String norm = FluxFigCsvCodec.normalizeIdentifier(col);
    return norm.startsWith("invert")
        || norm.endsWith("inverted")
        || norm.startsWith("enable")
        || norm.endsWith("enabled")
        || norm.startsWith("is");
  }

  private static boolean isNumericTypedColumnHeader(String col) {
    String norm = FluxFigCsvCodec.normalizeIdentifier(col);
    if ("robot".equals(norm)
        || "profile".equals(norm)
        || "preset".equals(norm)
        || "presetname".equals(norm)
        || "name".equals(norm)
        || "notes".equals(norm)
        || "qrcode".equals(norm)
        || "version".equals(norm)
        || "author".equals(norm)
        || "timestamp".equals(norm)
        || "configsha256".equals(norm)
        || "canbus".equals(norm)
        || "gravitytype".equals(norm)
        || "cameraname".equals(norm)
        || "batteryname".equals(norm)
        || "mechanism".equals(norm)
        || "corner".equals(norm)) {
      return false;
    }
    return norm.endsWith("meters")
        || norm.endsWith("rps")
        || norm.endsWith("rpm")
        || norm.endsWith("rot")
        || norm.endsWith("rotations")
        || norm.endsWith("deg")
        || norm.endsWith("degrees")
        || norm.endsWith("rad")
        || norm.endsWith("sec")
        || norm.endsWith("seconds")
        || norm.endsWith("ms")
        || norm.endsWith("amps")
        || norm.endsWith("volts")
        || norm.endsWith("mps")
        || norm.endsWith("scalar")
        || norm.endsWith("ratio")
        || "kp".equals(norm)
        || "ki".equals(norm)
        || "kd".equals(norm)
        || "ks".equals(norm)
        || "kv".equals(norm)
        || "ka".equals(norm)
        || "kg".equals(norm);
  }

  private static boolean startsWithNumericOrInvalidToken(String s) {
    if (FluxFigParameterValidator.isNonFiniteLiteral(s)) {
      return true;
    }
    char c = s.charAt(0);
    return (c >= '0' && c <= '9') || c == '-' || c == '+' || c == '.';
  }

  private static boolean isFiniteDoubleLiteral(String s) {
    try {
      double d = Double.parseDouble(s);
      return Double.isFinite(d);
    } catch (NumberFormatException e) {
      return false;
    }
  }
}
