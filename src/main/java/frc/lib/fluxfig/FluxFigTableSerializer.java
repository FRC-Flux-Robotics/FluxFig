package frc.lib.fluxfig;

import frc.lib.fluxfig.FluxFig.BatterySpec;
import frc.lib.fluxfig.FluxFig.CameraSpec;
import frc.lib.fluxfig.FluxFig.MechanismSpec;
import frc.lib.fluxfig.FluxFig.OverrideKey;
import frc.lib.fluxfig.FluxFig.ReleaseEntry;
import frc.lib.fluxfig.FluxFig.TableCellOverrideKey;
import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;

/**
 * Package-private comment- and header-preserving CSV table serializers and override-to-CSV builders
 * for {@link FluxFig}.
 */
final class FluxFigTableSerializer {

  private FluxFigTableSerializer() {}

  static String serializeRelationalTable(
      List<String> leadingComments, List<String> headers, List<Map<String, String>> rows) {
    StringBuilder sb = new StringBuilder();
    for (String cmt : leadingComments) {
      sb.append(cmt).append('\n');
    }
    for (int i = 0; i < headers.size(); i++) {
      if (i > 0) {
        sb.append(',');
      }
      sb.append(FluxFigCsvCodec.formatCsvCell(headers.get(i)));
    }
    sb.append('\n');
    for (Map<String, String> row : rows) {
      for (int i = 0; i < headers.size(); i++) {
        if (i > 0) {
          sb.append(',');
        }
        String val = FluxFigCsvCodec.findCellByColumnNameOrDefault(row, headers.get(i), "");
        sb.append(FluxFigCsvCodec.formatCsvCell(val));
      }
      sb.append('\n');
    }
    return sb.toString();
  }

  static String serializeCameraSpecsCsv(
      String rawExistingCsv,
      List<Map<String, String>> existingRows,
      String robot,
      List<CameraSpec> updatedSpecs) {
    String normRobot = FluxFigCsvCodec.normalizeProfileHeader(robot);
    List<String> leadingComments = FluxFigCsvCodec.extractLeadingCommentLines(rawExistingCsv);
    List<String> headers =
        FluxFigCsvCodec.extractHeaderColumns(
            rawExistingCsv,
            List.of(
                "robot",
                "cameraName",
                "portIndex",
                "xMeters",
                "yMeters",
                "zMeters",
                "rollDeg",
                "pitchDeg",
                "yawDeg",
                "stdDevScalar"));

    Map<String, Map<String, String>> existingByRobotAndName = new LinkedHashMap<>();
    List<Map<String, String>> mergedRows = new ArrayList<>();
    for (Map<String, String> row : existingRows) {
      String r =
          FluxFigCsvCodec.normalizeProfileHeader(
              FluxFigCsvCodec.findCellByColumnNameOrDefault(row, "robot", ""));
      String name = FluxFigCsvCodec.findCellByColumnNameOrDefault(row, "cameraName", "");
      existingByRobotAndName.put(
          r.toLowerCase(Locale.ROOT) + "|" + FluxFigCsvCodec.normalizeIdentifier(name), row);
      if (!r.equalsIgnoreCase(normRobot)) {
        mergedRows.add(row);
      }
    }
    for (CameraSpec s : updatedSpecs) {
      String lookupKey =
          normRobot.toLowerCase(Locale.ROOT)
              + "|"
              + FluxFigCsvCodec.normalizeIdentifier(s.cameraName());
      Map<String, String> row =
          new LinkedHashMap<>(
              existingByRobotAndName.getOrDefault(lookupKey, Collections.emptyMap()));
      FluxFigCsvCodec.putCellPreservingHeaderCase(row, headers, "robot", normRobot);
      FluxFigCsvCodec.putCellPreservingHeaderCase(row, headers, "cameraName", s.cameraName());
      FluxFigCsvCodec.putCellPreservingHeaderCase(
          row, headers, "portIndex", String.valueOf(s.portIndex()));
      FluxFigCsvCodec.putCellPreservingHeaderCase(
          row, headers, "xMeters", String.valueOf(s.xMeters()));
      FluxFigCsvCodec.putCellPreservingHeaderCase(
          row, headers, "yMeters", String.valueOf(s.yMeters()));
      FluxFigCsvCodec.putCellPreservingHeaderCase(
          row, headers, "zMeters", String.valueOf(s.zMeters()));
      FluxFigCsvCodec.putCellPreservingHeaderCase(
          row, headers, "rollDeg", String.valueOf(s.rollDeg()));
      FluxFigCsvCodec.putCellPreservingHeaderCase(
          row, headers, "pitchDeg", String.valueOf(s.pitchDeg()));
      FluxFigCsvCodec.putCellPreservingHeaderCase(
          row, headers, "yawDeg", String.valueOf(s.yawDeg()));
      FluxFigCsvCodec.putCellPreservingHeaderCase(
          row, headers, "stdDevScalar", String.valueOf(s.stdDevScalar()));
      mergedRows.add(row);
    }
    return serializeRelationalTable(leadingComments, headers, mergedRows);
  }

  static String serializeMechanismSpecsCsv(
      String rawExistingCsv,
      List<Map<String, String>> existingRows,
      String robot,
      List<MechanismSpec> updatedSpecs) {
    String normRobot = FluxFigCsvCodec.normalizeProfileHeader(robot);
    List<String> leadingComments = FluxFigCsvCodec.extractLeadingCommentLines(rawExistingCsv);
    List<String> headers =
        FluxFigCsvCodec.extractHeaderColumns(
            rawExistingCsv,
            List.of(
                "robot",
                "mechanism",
                "motorId",
                "canBus",
                "statorLimitAmps",
                "supplyLimitAmps",
                "slipCurrentAmps",
                "gravityType",
                "kP",
                "kI",
                "kD",
                "kS",
                "kV",
                "kA",
                "kG",
                "minPosRot",
                "maxPosRot",
                "followerMotorId",
                "invertFollower",
                "motorInverted",
                "gearRatio"));

    for (MechanismSpec s : updatedSpecs) {
      if (s.followerMotorId() != -1) {
        FluxFigCsvCodec.ensureHeaderPresent(headers, "followerMotorId");
      }
      if (s.invertFollower()) {
        FluxFigCsvCodec.ensureHeaderPresent(headers, "invertFollower");
      }
      if (s.motorInverted()) {
        FluxFigCsvCodec.ensureHeaderPresent(headers, "motorInverted");
      }
      if (Math.abs(s.gearRatio() - 1.0) > 1e-9) {
        FluxFigCsvCodec.ensureHeaderPresent(headers, "gearRatio");
      }
      if (s.moiKgM2() > 0.0) {
        FluxFigCsvCodec.ensureHeaderPresent(headers, "moiKgM2");
      }
    }

    Map<String, Map<String, String>> existingByRobotAndMech = new LinkedHashMap<>();
    List<Map<String, String>> mergedRows = new ArrayList<>();
    for (Map<String, String> row : existingRows) {
      String r =
          FluxFigCsvCodec.normalizeProfileHeader(
              FluxFigCsvCodec.findCellByColumnNameOrDefault(row, "robot", ""));
      String m = FluxFigCsvCodec.findCellByColumnNameOrDefault(row, "mechanism", "");
      existingByRobotAndMech.put(
          r.toLowerCase(Locale.ROOT) + "|" + FluxFigCsvCodec.normalizeIdentifier(m), row);
      if (!r.equalsIgnoreCase(normRobot)) {
        mergedRows.add(row);
      }
    }
    for (MechanismSpec m : updatedSpecs) {
      String lookupKey =
          normRobot.toLowerCase(Locale.ROOT)
              + "|"
              + FluxFigCsvCodec.normalizeIdentifier(m.mechanism());
      Map<String, String> row =
          new LinkedHashMap<>(
              existingByRobotAndMech.getOrDefault(lookupKey, Collections.emptyMap()));
      FluxFigCsvCodec.putCellPreservingHeaderCase(row, headers, "robot", normRobot);
      FluxFigCsvCodec.putCellPreservingHeaderCase(row, headers, "mechanism", m.mechanism());
      FluxFigCsvCodec.putCellPreservingHeaderCase(
          row, headers, "motorId", String.valueOf(m.motorId()));
      FluxFigCsvCodec.putCellPreservingHeaderCase(row, headers, "canBus", m.canBus());
      FluxFigCsvCodec.putCellPreservingHeaderCase(
          row, headers, "statorLimitAmps", String.valueOf(m.statorLimitAmps()));
      FluxFigCsvCodec.putCellPreservingHeaderCase(
          row, headers, "supplyLimitAmps", String.valueOf(m.supplyLimitAmps()));
      FluxFigCsvCodec.putCellPreservingHeaderCase(
          row, headers, "slipCurrentAmps", String.valueOf(m.slipCurrentAmps()));
      FluxFigCsvCodec.putCellPreservingHeaderCase(row, headers, "gravityType", m.gravityType());
      FluxFigCsvCodec.putCellPreservingHeaderCase(row, headers, "kP", String.valueOf(m.kP()));
      FluxFigCsvCodec.putCellPreservingHeaderCase(row, headers, "kI", String.valueOf(m.kI()));
      FluxFigCsvCodec.putCellPreservingHeaderCase(row, headers, "kD", String.valueOf(m.kD()));
      FluxFigCsvCodec.putCellPreservingHeaderCase(row, headers, "kS", String.valueOf(m.kS()));
      FluxFigCsvCodec.putCellPreservingHeaderCase(row, headers, "kV", String.valueOf(m.kV()));
      FluxFigCsvCodec.putCellPreservingHeaderCase(row, headers, "kA", String.valueOf(m.kA()));
      FluxFigCsvCodec.putCellPreservingHeaderCase(row, headers, "kG", String.valueOf(m.kG()));
      FluxFigCsvCodec.putCellPreservingHeaderCase(
          row, headers, "minPosRot", String.valueOf(m.minPosRot()));
      FluxFigCsvCodec.putCellPreservingHeaderCase(
          row, headers, "maxPosRot", String.valueOf(m.maxPosRot()));
      if (FluxFigCsvCodec.containsNormalizedHeader(headers, "followerMotorId")) {
        FluxFigCsvCodec.putCellPreservingHeaderCase(
            row, headers, "followerMotorId", String.valueOf(m.followerMotorId()));
      }
      if (FluxFigCsvCodec.containsNormalizedHeader(headers, "invertFollower")) {
        FluxFigCsvCodec.putCellPreservingHeaderCase(
            row, headers, "invertFollower", String.valueOf(m.invertFollower()));
      }
      if (FluxFigCsvCodec.containsNormalizedHeader(headers, "motorInverted")) {
        FluxFigCsvCodec.putCellPreservingHeaderCase(
            row, headers, "motorInverted", String.valueOf(m.motorInverted()));
      }
      if (FluxFigCsvCodec.containsNormalizedHeader(headers, "gearRatio")) {
        FluxFigCsvCodec.putCellPreservingHeaderCase(
            row, headers, "gearRatio", String.valueOf(m.gearRatio()));
      }
      if (FluxFigCsvCodec.containsNormalizedHeader(headers, "moiKgM2")) {
        FluxFigCsvCodec.putCellPreservingHeaderCase(
            row, headers, "moiKgM2", String.valueOf(m.moiKgM2()));
      }
      mergedRows.add(row);
    }
    return serializeRelationalTable(leadingComments, headers, mergedRows);
  }

  static String serializeBatterySpecsCsv(
      String rawExistingCsv,
      List<Map<String, String>> existingRows,
      List<BatterySpec> updatedBatteries) {
    List<String> leadingComments = FluxFigCsvCodec.extractLeadingCommentLines(rawExistingCsv);
    List<String> headers =
        FluxFigCsvCodec.extractHeaderColumns(
            rawExistingCsv,
            List.of(
                "batteryName",
                "qrCode",
                "purchaseYear",
                "nominalRintMilliOhms",
                "maxAllowedRintMilliOhms"));

    Map<String, Map<String, String>> existingByName = new LinkedHashMap<>();
    for (Map<String, String> row : existingRows) {
      String name = FluxFigCsvCodec.findCellByColumnNameOrDefault(row, "batteryName", "");
      existingByName.put(FluxFigCsvCodec.normalizeIdentifier(name), row);
    }

    List<Map<String, String>> mergedRows = new ArrayList<>();
    Set<String> updatedKeys = new LinkedHashSet<>();
    for (BatterySpec b : updatedBatteries) {
      String normName = FluxFigCsvCodec.normalizeIdentifier(b.batteryName());
      updatedKeys.add(normName);
      Map<String, String> row =
          new LinkedHashMap<>(existingByName.getOrDefault(normName, Collections.emptyMap()));
      FluxFigCsvCodec.putCellPreservingHeaderCase(row, headers, "batteryName", b.batteryName());
      FluxFigCsvCodec.putCellPreservingHeaderCase(row, headers, "qrCode", b.qrCode());
      FluxFigCsvCodec.putCellPreservingHeaderCase(
          row, headers, "purchaseYear", String.valueOf(b.purchaseYear()));
      FluxFigCsvCodec.putCellPreservingHeaderCase(
          row, headers, "nominalRintMilliOhms", String.valueOf(b.nominalRintMilliOhms()));
      FluxFigCsvCodec.putCellPreservingHeaderCase(
          row, headers, "maxAllowedRintMilliOhms", String.valueOf(b.maxAllowedRintMilliOhms()));
      mergedRows.add(row);
    }
    for (Map<String, String> existingRow : existingRows) {
      String name = FluxFigCsvCodec.findCellByColumnNameOrDefault(existingRow, "batteryName", "");
      if (!updatedKeys.contains(FluxFigCsvCodec.normalizeIdentifier(name))) {
        mergedRows.add(existingRow);
      }
    }
    return serializeRelationalTable(leadingComments, headers, mergedRows);
  }

  static String serializeReleaseEntryCsv(
      String rawReleasesCsv, List<Map<String, String>> existingRows, ReleaseEntry newEntry) {
    List<String> leadingComments = FluxFigCsvCodec.extractLeadingCommentLines(rawReleasesCsv);
    List<String> headers =
        FluxFigCsvCodec.extractHeaderColumns(
            rawReleasesCsv, List.of("version", "configSha256", "timestamp", "author", "notes"));
    List<Map<String, String>> rows = new ArrayList<>(existingRows);
    Map<String, String> newRow = new LinkedHashMap<>();
    FluxFigCsvCodec.putCellPreservingHeaderCase(newRow, headers, "version", newEntry.version());
    FluxFigCsvCodec.putCellPreservingHeaderCase(
        newRow, headers, "configSha256", newEntry.configSha256());
    FluxFigCsvCodec.putCellPreservingHeaderCase(newRow, headers, "timestamp", newEntry.timestamp());
    FluxFigCsvCodec.putCellPreservingHeaderCase(newRow, headers, "author", newEntry.author());
    FluxFigCsvCodec.putCellPreservingHeaderCase(newRow, headers, "notes", newEntry.notes());
    rows.add(newRow);
    return serializeRelationalTable(leadingComments, headers, rows);
  }

  static Map<String, String> buildCandidateFilesWithOverridesApplied(
      FluxFig fig,
      Map<String, String> rawCsvFiles,
      Map<OverrideKey, String> runtimeOverrides,
      Map<TableCellOverrideKey, String> tableCellOverrides,
      Map<String, List<String>> parameterHeaders,
      Map<String, Map<String, String>> parameterTable,
      Map<String, String> parameterKeySourceFile) {
    Map<String, String> candidateFiles = new LinkedHashMap<>(rawCsvFiles);

    if (!runtimeOverrides.isEmpty()) {
      Set<String> affectedFiles = new LinkedHashSet<>();
      for (OverrideKey ok : runtimeOverrides.keySet()) {
        String key = fig.resolveCanonicalParameterKey(ok.key());
        affectedFiles.add(parameterKeySourceFile.getOrDefault(key, "parameters.csv"));
      }

      for (String targetFile : affectedFiles) {
        String rawParams = candidateFiles.get(targetFile);
        List<String> leadingComments = FluxFigCsvCodec.extractLeadingCommentLines(rawParams);
        List<String> rawHeaders =
            FluxFigCsvCodec.extractHeaderColumns(rawParams, List.of("key", "DEFAULT"));
        String keyHeader = rawHeaders.isEmpty() ? "key" : rawHeaders.get(0);
        List<String> profileHeaders = new ArrayList<>();
        List<String> normProfiles = new ArrayList<>();
        for (int i = 1; i < rawHeaders.size(); i++) {
          profileHeaders.add(rawHeaders.get(i));
          normProfiles.add(FluxFigCsvCodec.normalizeProfileHeader(rawHeaders.get(i)));
        }
        String tableStem = FluxFigCsvCodec.stripCsvExtension(targetFile).toLowerCase(Locale.ROOT);
        if (profileHeaders.isEmpty()) {
          for (String p :
              parameterHeaders.getOrDefault(tableStem, new ArrayList<>(List.of("DEFAULT")))) {
            profileHeaders.add(p);
            normProfiles.add(FluxFigCsvCodec.normalizeProfileHeader(p));
          }
        }

        Map<String, Map<String, String>> updatedParams = new LinkedHashMap<>();
        for (Map.Entry<String, Map<String, String>> e : parameterTable.entrySet()) {
          String srcFile = parameterKeySourceFile.getOrDefault(e.getKey(), "parameters.csv");
          if (targetFile.equalsIgnoreCase(srcFile)) {
            updatedParams.put(e.getKey(), new LinkedHashMap<>(e.getValue()));
          }
        }
        for (Map.Entry<OverrideKey, String> ov : runtimeOverrides.entrySet()) {
          String prof = ov.getKey().profile();
          String key = fig.resolveCanonicalParameterKey(ov.getKey().key());
          String srcFile = parameterKeySourceFile.getOrDefault(key, "parameters.csv");
          if (!targetFile.equalsIgnoreCase(srcFile)) {
            continue;
          }
          if (!normProfiles.contains(prof)) {
            profileHeaders.add(prof);
            normProfiles.add(prof);
          }
          updatedParams.computeIfAbsent(key, k -> new LinkedHashMap<>()).put(prof, ov.getValue());
        }

        StringBuilder sb = new StringBuilder();
        for (String cmt : leadingComments) {
          sb.append(cmt).append('\n');
        }
        sb.append(FluxFigCsvCodec.formatCsvCell(keyHeader));
        for (String ph : profileHeaders) {
          sb.append(',').append(FluxFigCsvCodec.formatCsvCell(ph));
        }
        sb.append('\n');
        for (Map.Entry<String, Map<String, String>> rowEntry : updatedParams.entrySet()) {
          sb.append(FluxFigCsvCodec.formatCsvCell(rowEntry.getKey()));
          Map<String, String> cells = rowEntry.getValue();
          for (String np : normProfiles) {
            sb.append(',').append(FluxFigCsvCodec.formatCsvCell(cells.getOrDefault(np, "")));
          }
          sb.append('\n');
        }
        candidateFiles.put(targetFile, FluxFigCsvCodec.normalizeLineEndings(sb.toString()));
      }
    }

    if (!tableCellOverrides.isEmpty()) {
      Set<String> affectedTables = new LinkedHashSet<>();
      for (TableCellOverrideKey tk : tableCellOverrides.keySet()) {
        affectedTables.add(tk.tableName());
      }
      for (String tableName : affectedTables) {
        String fileName = tableName + ".csv";
        String rawTableCsv = candidateFiles.get(fileName);
        List<String> leadingComments = FluxFigCsvCodec.extractLeadingCommentLines(rawTableCsv);
        List<Map<String, String>> updatedRows = fig.getTableWithCellOverrides(tableName);
        List<String> headers =
            FluxFigCsvCodec.extractHeaderColumns(
                rawTableCsv,
                updatedRows.isEmpty() ? List.of() : new ArrayList<>(updatedRows.get(0).keySet()));
        if (!headers.isEmpty()) {
          String serialized = serializeRelationalTable(leadingComments, headers, updatedRows);
          candidateFiles.put(fileName, FluxFigCsvCodec.normalizeLineEndings(serialized));
        }
      }
    }

    return candidateFiles;
  }
}
