package frc.lib.fluxfig;

import frc.lib.fluxfig.FluxFig.BatterySpec;
import frc.lib.fluxfig.FluxFig.CameraSpec;
import frc.lib.fluxfig.FluxFig.MechanismSpec;
import frc.lib.fluxfig.FluxFig.ReleaseEntry;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Objects;
import java.util.Optional;

/**
 * Package-private typed query, hierarchy resolution, and validation delegate backing {@link
 * FluxFig}'s public read/save facade.
 */
final class FluxFigQueries {

  private FluxFigQueries() {}

  static List<String> buildProfileHierarchy(String profile) {
    List<String> chain = new ArrayList<>(3);
    String norm = FluxFigCsvCodec.normalizeProfileHeader(profile);
    if (!norm.isEmpty()) {
      chain.add(norm);
      int colon = norm.indexOf(':');
      if (colon > 0) {
        String base = norm.substring(0, colon);
        if (!chain.contains(base)) {
          chain.add(base);
        }
      }
    }
    if (!chain.contains("DEFAULT")) {
      chain.add("DEFAULT");
    }
    return chain;
  }

  static List<String> validateStrict(FluxFig fig, FluxFigStore store) {
    List<String> combinedParseErrors =
        new ArrayList<>(store.csvParseErrors.size() + store.parseErrors.size());
    combinedParseErrors.addAll(store.csvParseErrors);
    combinedParseErrors.addAll(store.parseErrors);
    return FluxFigValidator.validateStrict(
        fig,
        store.rawCsvFiles,
        combinedParseErrors,
        store.parameterHeaders,
        store.parameterTable,
        store.runtimeOverrides,
        store.relationalTables,
        store.registeredTableSchemas,
        store.allMechanismRows,
        store.cameraSpecs,
        store.allBatteryRows,
        store.aprilTagSpecs);
  }

  static double getDouble(FluxFig fig, FluxFigStore store, String key) {
    String raw = fig.getString(key);
    try {
      double parsed = Double.parseDouble(raw.trim());
      if (!Double.isFinite(parsed)) {
        throw new IllegalArgumentException(
            "parameters.csv [profile '"
                + store.activeProfile
                + "', key '"
                + key
                + "']: non-finite double value '"
                + raw
                + "'");
      }
      return parsed;
    } catch (NumberFormatException e) {
      throw new IllegalArgumentException(
          "parameters.csv [profile '"
              + store.activeProfile
              + "', key '"
              + key
              + "']: invalid double value '"
              + raw
              + "'",
          e);
    }
  }

  static int getInt(FluxFig fig, FluxFigStore store, String key) {
    String raw = fig.getString(key);
    try {
      return Integer.parseInt(raw.trim());
    } catch (NumberFormatException e) {
      throw new IllegalArgumentException(
          "parameters.csv [profile '"
              + store.activeProfile
              + "', key '"
              + key
              + "']: invalid int value '"
              + raw
              + "'",
          e);
    }
  }

  static boolean getBoolean(FluxFig fig, FluxFigStore store, String key) {
    String raw = fig.getString(key);
    try {
      return FluxFigRecordBinder.parseStrictBoolean(raw.trim());
    } catch (IllegalArgumentException e) {
      throw new IllegalArgumentException(
          "parameters.csv [profile '"
              + store.activeProfile
              + "', key '"
              + key
              + "']: "
              + e.getMessage(),
          e);
    }
  }

  static Optional<ReleaseEntry> getMatchingRelease(FluxFigStore store) {
    for (int i = store.releases.size() - 1; i >= 0; i--) {
      ReleaseEntry rel = store.releases.get(i);
      if (rel.configSha256().equalsIgnoreCase(store.configSha256)) {
        return Optional.of(rel);
      }
    }
    return Optional.empty();
  }

  static String getEffectiveVersion(FluxFig fig, FluxFigStore store) {
    Optional<ReleaseEntry> rel = getMatchingRelease(store);
    String base =
        rel.map(r -> r.version() + " (" + store.configSha256 + ")").orElse(store.configSha256);
    return fig.isModified() ? base + "-MODIFIED" : base;
  }

  static <T extends Record> List<T> bindTable(
      FluxFig fig,
      FluxFigStore store,
      FluxFigTuning tuning,
      String tableName,
      String profileOrNull,
      Class<T> recordClass) {
    String cleanTable = FluxFigCsvCodec.stripCsvExtension(tableName).toLowerCase(Locale.ROOT);
    store.registeredTableSchemas.put(cleanTable, Objects.requireNonNull(recordClass));
    List<Map<String, String>> rows =
        profileOrNull == null
            ? store.getTableWithCellOverrides(tableName)
            : fig.getTableForProfile(tableName, profileOrNull);
    List<T> bound =
        FluxFigRecordBinder.bindRowsToRecord(cleanTable + ".csv", rows, recordClass, false, null);
    String effectiveProf = profileOrNull == null ? store.activeProfile : profileOrNull;
    tuning.maybePublishTunableTableRows(tableName, effectiveProf, rows, recordClass);
    return bound;
  }

  static <T extends Record> T getRequiredRowByKey(
      FluxFig fig, FluxFigStore store, String tableName, Object rowKey, Class<T> recordClass) {
    return fig.getRowByKey(tableName, store.activeProfile, rowKey, recordClass)
        .orElseThrow(() ->
            new IllegalArgumentException(
                "Missing row key '"
                    + rowKey
                    + "' in table '"
                    + tableName
                    + "' for profile '"
                    + store.activeProfile
                    + "'"));
  }

  static boolean hasMechanismSpec(FluxFigStore store, String robotOrProfile, String mechanism) {
    for (String candidateProfile : buildProfileHierarchy(robotOrProfile)) {
      if (store.mechanismSpecs.containsKey(candidateProfile + ":" + mechanism)) {
        return true;
      }
    }
    return false;
  }

  static MechanismSpec getMechanismSpec(
      FluxFigStore store, String robotOrProfile, String mechanism) {
    for (String candidateProfile : buildProfileHierarchy(robotOrProfile)) {
      MechanismSpec spec = store.mechanismSpecs.get(candidateProfile + ":" + mechanism);
      if (spec != null) {
        return spec.withCanBus(store.resolveEffectiveCanBus(robotOrProfile, spec.canBus()));
      }
    }
    throw new IllegalArgumentException(
        "Unknown mechanism spec: " + robotOrProfile + ":" + mechanism);
  }

  static List<CameraSpec> getCamerasForRobot(FluxFigStore store, String robotOrProfile) {
    for (String candidateProfile : buildProfileHierarchy(robotOrProfile)) {
      List<CameraSpec> out = new ArrayList<>();
      for (CameraSpec c : store.cameraSpecs) {
        if (c.robot().equalsIgnoreCase(candidateProfile)) {
          out.add(c);
        }
      }
      if (!out.isEmpty()) {
        return Collections.unmodifiableList(out);
      }
    }
    return Collections.emptyList();
  }

  static void saveCameraSpecs(
      FluxFig fig, FluxFigStore store, String robot, List<CameraSpec> updatedSpecs)
      throws IOException {
    String serialized =
        FluxFigTableSerializer.serializeCameraSpecsCsv(
            store.rawCsvFiles.get("cameras.csv"), fig.getTable("cameras"), robot, updatedSpecs);
    store.applyAndPersistTableUpdate("cameras.csv", serialized);
  }

  static void saveMechanismSpecs(
      FluxFig fig, FluxFigStore store, String robot, List<MechanismSpec> updatedSpecs)
      throws IOException {
    String serialized =
        FluxFigTableSerializer.serializeMechanismSpecsCsv(
            store.rawCsvFiles.get("mechanisms.csv"),
            fig.getTable("mechanisms"),
            robot,
            updatedSpecs);
    store.applyAndPersistTableUpdate("mechanisms.csv", serialized);
  }

  static void saveBatterySpecs(FluxFig fig, FluxFigStore store, List<BatterySpec> updatedBatteries)
      throws IOException {
    String serialized =
        FluxFigTableSerializer.serializeBatterySpecsCsv(
            store.rawCsvFiles.get("batteries.csv"), fig.getTable("batteries"), updatedBatteries);
    store.applyAndPersistTableUpdate("batteries.csv", serialized);
  }
}
