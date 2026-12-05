package frc.lib.fluxfig;

import frc.lib.fluxfig.FluxFig.Mode;
import frc.lib.fluxfig.FluxFig.Tunable;
import frc.lib.fluxfig.FluxFig.TuningBackend;
import java.io.IOException;
import java.lang.reflect.RecordComponent;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Objects;
import java.util.Optional;
import java.util.Set;

/**
 * Package-private live {@link Mode#TUNING} coordinator managing dashboard topic publishing,
 * structural column/key guards, input validation during {@link #pollTuning}, FMS production lock,
 * and atomic RAM-disk snapshot writes.
 */
final class FluxFigTuning {

  static final Set<String> STRUCTURAL_PARAMETER_KEYS =
      Set.of(
          "controllerprofile",
          "swervecanbus",
          "drivecanbus",
          "mechcanbus",
          "auxcanbus",
          "visionbackend",
          "coordinatesystem",
          "simulatemissingmechanisms",
          "drivestatorlimitamps",
          "drivesupplylimitamps",
          "driveslipcurrentamps",
          "pigeonid",
          "trackwidthmeters",
          "wheelbasemeters",
          "wheelradiusmeters",
          "drivegearratio",
          "turngearratio",
          "loopperiodms",
          "odometryfrequencyhz");

  static final Set<String> STRUCTURAL_MECHANISM_COLUMNS =
      Set.of(
          "robot",
          "mechanism",
          "motorid",
          "canbus",
          "statorlimitamps",
          "supplylimitamps",
          "slipcurrentamps",
          "gravitytype",
          "followermotorid",
          "invertfollower",
          "motorinverted",
          "gearratio",
          "moikgm2");

  static final Set<String> STRUCTURAL_SWERVE_COLUMNS =
      Set.of(
          "robot",
          "corner",
          "driveid",
          "drivemotorid",
          "turnid",
          "turnmotorid",
          "cancoderid",
          "driveinverted",
          "invertdrive",
          "turninverted",
          "invertturn",
          "encoderoffsetrot",
          "canbus");

  private enum ValueKind {
    DOUBLE,
    INTEGER,
    BOOLEAN,
    STRING
  }

  private record BoundTuningTopic(
      String topic,
      boolean isTableCell,
      String tableName,
      String profile,
      String rowKey,
      String columnOrKey,
      String publishedBaseline,
      ValueKind valueKind) {}

  private record RegisteredTunableCell(String tableName, String rowKey, String column) {}

  private final Map<String, BoundTuningTopic> boundTuningTopics = new LinkedHashMap<>();
  private final Set<String> registeredTunableParamKeys = new LinkedHashSet<>();
  private final Set<RegisteredTunableCell> registeredTunableTableCells = new LinkedHashSet<>();

  private Mode mode = Mode.PRODUCTION;
  private boolean productionLocked = false;
  private boolean fmsLocked = false;
  private TuningBackend tuningBackend = null;
  private Path tmpTunedSnapshotPath = null;

  Mode getMode() {
    return mode;
  }

  boolean isProductionLocked() {
    return productionLocked;
  }

  boolean isFmsLocked() {
    return fmsLocked;
  }

  boolean hasBackend() {
    return tuningBackend != null;
  }

  void lockProduction() {
    this.mode = Mode.PRODUCTION;
    this.productionLocked = true;
    this.boundTuningTopics.clear();
  }

  void clearBoundTopics() {
    boundTuningTopics.clear();
  }

  void setMode(FluxFig owner, Mode newMode) {
    Objects.requireNonNull(newMode);
    if (this.fmsLocked && newMode == Mode.TUNING) {
      return;
    }
    this.mode = newMode;
    if (newMode == Mode.PRODUCTION) {
      boundTuningTopics.clear();
      this.productionLocked = true;
    } else {
      this.productionLocked = false;
      if (tuningBackend != null) {
        publishRegisteredTunableParameters(owner);
      }
    }
  }

  void enableTuning(FluxFig owner, TuningBackend backend) {
    this.tuningBackend = Objects.requireNonNull(backend);
    if (this.fmsLocked) {
      return;
    }
    this.mode = Mode.TUNING;
    this.productionLocked = false;
    publishRegisteredTunableParameters(owner);
  }

  void disableTuningAndDiscardOverrides(FluxFig owner) {
    this.mode = Mode.PRODUCTION;
    this.productionLocked = true;
    this.boundTuningTopics.clear();
    owner.clearOverrides();
  }

  void lockProductionOnFms(FluxFig owner, boolean isFmsAttached) {
    this.fmsLocked = isFmsAttached;
    if (isFmsAttached) {
      this.productionLocked = true;
      if (this.mode != Mode.PRODUCTION || owner.isModified()) {
        disableTuningAndDiscardOverrides(owner);
      }
    }
  }

  void setTmpTunedSnapshotPath(Path tmpSnapshotPath) {
    this.tmpTunedSnapshotPath = tmpSnapshotPath;
  }

  void writeTunedSnapshot(FluxFig owner, Path targetFile) throws IOException {
    Objects.requireNonNull(targetFile, "targetFile must not be null");
    FluxFigCsvCodec.writeFileAtomically(targetFile, owner.getEffectiveSnapshot());
  }

  void assertMutableForOverride(String description) {
    if (productionLocked && mode == Mode.PRODUCTION) {
      throw new IllegalStateException(
          "Cannot " + description + " while FluxFig is locked in Mode.PRODUCTION");
    }
  }

  void registerTunableParameters(FluxFig owner, String... keys) {
    FluxFigStore store = owner.store();
    if (keys == null || keys.length == 0) {
      for (String k : store.parameterTable.keySet()) {
        if (!FluxFig.isStructuralParameterKey(k)) {
          registeredTunableParamKeys.add(k);
        }
      }
    } else {
      for (String k : keys) {
        if (k != null && !k.isBlank()) {
          if (FluxFig.isStructuralParameterKey(k)) {
            throw new IllegalArgumentException(
                "Refusing to expose structural/safety parameter for live tuning: " + k);
          }
          registeredTunableParamKeys.add(store.resolveCanonicalParameterKey(k));
        }
      }
    }
    if (mode == Mode.TUNING && tuningBackend != null) {
      publishRegisteredTunableParameters(owner);
    }
  }

  void registerTunableTableCell(FluxFig owner, String tableName, String rowKey, String column) {
    if (tableName == null
        || tableName.isBlank()
        || rowKey == null
        || rowKey.isBlank()
        || column == null
        || column.isBlank()) {
      throw new IllegalArgumentException("tableName, rowKey, and column must be non-blank");
    }
    String cleanTable = FluxFigCsvCodec.stripCsvExtension(tableName).toLowerCase(Locale.ROOT);
    String normCol = FluxFigCsvCodec.normalizeIdentifier(column);
    if ("mechanisms".equals(cleanTable) && FluxFig.STRUCTURAL_MECHANISM_COLUMNS.contains(normCol)) {
      throw new IllegalArgumentException(
          "Refusing to expose structural mechanism column for live tuning: "
              + cleanTable
              + "."
              + column);
    }
    if ("swerve_modules".equals(cleanTable)
        && FluxFig.STRUCTURAL_SWERVE_COLUMNS.contains(normCol)) {
      throw new IllegalArgumentException(
          "Refusing to expose structural swerve_modules column for live tuning: "
              + cleanTable
              + "."
              + column);
    }
    registeredTunableTableCells.add(
        new RegisteredTunableCell(cleanTable, rowKey.trim(), column.trim()));
    if (mode == Mode.TUNING && tuningBackend != null) {
      publishRegisteredTunableParameters(owner);
    }
  }

  void publishRegisteredTunableParameters(FluxFig owner) {
    if (mode != Mode.TUNING || tuningBackend == null) {
      return;
    }
    FluxFigStore store = owner.store();
    String activeProfile = store.activeProfile;
    Set<String> keysToPublish =
        registeredTunableParamKeys.isEmpty()
            ? defaultTunableParameterKeys(store)
            : registeredTunableParamKeys;
    for (String rawKey : keysToPublish) {
      if (FluxFig.isStructuralParameterKey(rawKey)) {
        continue;
      }
      String canonicalKey = store.resolveCanonicalParameterKey(rawKey);
      Optional<String> valOpt = store.resolveEffectiveParameter(activeProfile, canonicalKey);
      if (valOpt.isPresent()) {
        String topic = FluxFig.TUNING_TOPIC_PREFIX + "parameters/" + canonicalKey;
        String val = valOpt.get();
        tuningBackend.publish(topic, val);
        boundTuningTopics.put(
            topic,
            new BoundTuningTopic(
                topic,
                false,
                "parameters",
                activeProfile,
                "",
                canonicalKey,
                val,
                inferValueKindFromLiteral(val)));
      }
    }
    for (RegisteredTunableCell cell : registeredTunableTableCells) {
      Optional<String> cellOpt =
          resolveTableCellEffective(
              owner, cell.tableName(), activeProfile, cell.rowKey(), cell.column());
      if (cellOpt.isPresent()) {
        String topic =
            FluxFig.TUNING_TOPIC_PREFIX
                + cell.tableName()
                + "/"
                + cell.rowKey()
                + "/"
                + cell.column();
        String val = cellOpt.get();
        tuningBackend.publish(topic, val);
        boundTuningTopics.put(
            topic,
            new BoundTuningTopic(
                topic,
                true,
                cell.tableName(),
                activeProfile,
                cell.rowKey(),
                cell.column(),
                val,
                inferValueKindFromLiteral(val)));
      }
    }
  }

  <T extends Record> void maybePublishTunableTableRows(
      String tableName, String profile, List<Map<String, String>> rows, Class<T> recordClass) {
    if (mode != Mode.TUNING || tuningBackend == null || rows.isEmpty()) {
      return;
    }
    RecordComponent[] components = recordClass.getRecordComponents();
    List<RecordComponent> tunableComps = new ArrayList<>();
    for (RecordComponent rc : components) {
      if (rc.getAnnotation(Tunable.class) != null) {
        tunableComps.add(rc);
      }
    }
    if (tunableComps.isEmpty()) {
      return;
    }
    String cleanTable = FluxFigCsvCodec.stripCsvExtension(tableName);
    String normProf = FluxFigCsvCodec.normalizeProfileHeader(profile);
    String keyCol = FluxFigRecordBinder.findRowKeyColumnHeader(rows.get(0), recordClass);
    if (keyCol == null) {
      return;
    }
    for (Map<String, String> row : rows) {
      String rowKey = row.getOrDefault(keyCol, "").trim();
      if (rowKey.isEmpty()) {
        continue;
      }
      for (RecordComponent tc : tunableComps) {
        String compName = tc.getName();
        String val = FluxFigCsvCodec.findCellByColumnNameOrDefault(row, compName, "");
        String topic = FluxFig.TUNING_TOPIC_PREFIX + cleanTable + "/" + rowKey + "/" + compName;
        if (!boundTuningTopics.containsKey(topic)) {
          tuningBackend.publish(topic, val);
          boundTuningTopics.put(
              topic,
              new BoundTuningTopic(
                  topic,
                  true,
                  cleanTable.toLowerCase(Locale.ROOT),
                  normProf,
                  rowKey,
                  compName,
                  val,
                  inferValueKindFromType(tc.getType(), val)));
        }
      }
    }
  }

  int pollTuning(FluxFig owner) {
    if (mode != Mode.TUNING || tuningBackend == null || boundTuningTopics.isEmpty()) {
      return 0;
    }
    int changedCount = 0;
    for (Map.Entry<String, BoundTuningTopic> entry :
        new ArrayList<>(boundTuningTopics.entrySet())) {
      BoundTuningTopic bound = entry.getValue();
      Optional<String> latestOpt = tuningBackend.read(bound.topic());
      if (latestOpt.isEmpty()) {
        continue;
      }
      String latest = latestOpt.get().trim();
      if (latest.isEmpty() || latest.equals(bound.publishedBaseline())) {
        continue;
      }
      if (!isValidDashboardValue(bound.valueKind(), latest)) {
        continue;
      }
      if (bound.isTableCell()) {
        owner.setTableCellOverride(
            bound.tableName(), bound.profile(), bound.rowKey(), bound.columnOrKey(), latest);
      } else {
        owner.setOverride(bound.profile(), bound.columnOrKey(), latest);
      }
      boundTuningTopics.put(
          bound.topic(),
          new BoundTuningTopic(
              bound.topic(),
              bound.isTableCell(),
              bound.tableName(),
              bound.profile(),
              bound.rowKey(),
              bound.columnOrKey(),
              latest,
              bound.valueKind()));
      changedCount++;
    }
    if (changedCount > 0 && tmpTunedSnapshotPath != null) {
      try {
        writeTunedSnapshot(owner, tmpTunedSnapshotPath);
      } catch (IOException ignored) {
      }
    }
    return changedCount;
  }

  private static Optional<String> resolveTableCellEffective(
      FluxFig owner, String tableName, String profile, String rowKey, String column) {
    List<Map<String, String>> rows = owner.getTableForProfile(tableName, profile);
    if (rows.isEmpty()) {
      return Optional.empty();
    }
    String keyCol =
        "mechanisms".equalsIgnoreCase(tableName)
            ? "mechanism"
            : ("cameras".equalsIgnoreCase(tableName)
                ? "cameraName"
                : ("batteries".equalsIgnoreCase(tableName) ? "batteryName" : null));
    for (Map<String, String> row : rows) {
      String candidateKey =
          keyCol != null
              ? FluxFigCsvCodec.findCellByColumnNameOrDefault(row, keyCol, "")
              : FluxFigCsvCodec.findCellByColumnNameOrDefault(row, "preset", "");
      if (candidateKey.equalsIgnoreCase(rowKey)) {
        String val = FluxFigCsvCodec.findCellByColumnName(row, column);
        if (val != null && !val.isBlank()) {
          return Optional.of(val.trim());
        }
      }
    }
    return Optional.empty();
  }

  private static Set<String> defaultTunableParameterKeys(FluxFigStore store) {
    Set<String> out = new LinkedHashSet<>();
    for (String k : store.parameterTable.keySet()) {
      if (!FluxFig.isStructuralParameterKey(k)) {
        Optional<String> val = store.resolveEffectiveParameter(store.activeProfile, k);
        if (val.isPresent() && isFiniteNumericLiteral(val.get())) {
          out.add(k);
        }
      }
    }
    return out;
  }

  private static ValueKind inferValueKindFromType(Class<?> type, String baseline) {
    if (type == double.class
        || type == Double.class
        || type == float.class
        || type == Float.class) {
      return ValueKind.DOUBLE;
    }
    if (type == int.class || type == Integer.class || type == long.class || type == Long.class) {
      return ValueKind.INTEGER;
    }
    if (type == boolean.class || type == Boolean.class) {
      return ValueKind.BOOLEAN;
    }
    return inferValueKindFromLiteral(baseline);
  }

  private static ValueKind inferValueKindFromLiteral(String literal) {
    if (literal == null) {
      return ValueKind.STRING;
    }
    String trimmed = literal.trim();
    if ("true".equalsIgnoreCase(trimmed) || "false".equalsIgnoreCase(trimmed)) {
      return ValueKind.BOOLEAN;
    }
    if (isFiniteNumericLiteral(trimmed)) {
      return ValueKind.DOUBLE;
    }
    return ValueKind.STRING;
  }

  private static boolean isValidDashboardValue(ValueKind kind, String rawValue) {
    if (FluxFigParameterValidator.isNonFiniteLiteral(rawValue)) {
      return false;
    }
    return switch (kind) {
      case DOUBLE -> isFiniteNumericLiteral(rawValue);
      case INTEGER -> {
        try {
          Long.parseLong(rawValue);
          yield true;
        } catch (NumberFormatException e) {
          yield false;
        }
      }
      case BOOLEAN -> "true".equalsIgnoreCase(rawValue) || "false".equalsIgnoreCase(rawValue);
      case STRING -> true;
    };
  }

  private static boolean isFiniteNumericLiteral(String s) {
    try {
      double parsed = Double.parseDouble(s.trim());
      return Double.isFinite(parsed);
    } catch (NumberFormatException e) {
      return false;
    }
  }
}
