package frc.lib.fluxfig;

import java.io.IOException;
import java.lang.annotation.ElementType;
import java.lang.annotation.Retention;
import java.lang.annotation.RetentionPolicy;
import java.lang.annotation.Target;
import java.nio.file.Path;
import java.time.Clock;
import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Objects;
import java.util.Optional;
import java.util.Set;
import java.util.function.Consumer;

/**
 * Pure-Java 17 standalone CSV configuration engine, 1-cell controller fallback resolver,
 * schema-free relational table binder, live floor-tuning &amp; distance-table interpolator,
 * deterministic {@code ConfigSHA256} stamper, version harvester, and hardware safety validator.
 */
public final class FluxFig {

  /** Remote file inside {@code deploy/configs/} written by {@code FluxTray} to switch profiles. */
  public static final String ACTIVE_PROFILE_FILE = "active-profile.txt";

  /** Canonical POSIX path on roboRIO / SystemCore for temporary live-tuned snapshots. */
  public static final String DEFAULT_TMP_TUNED_SNAPSHOT_REMOTE_PATH =
      FluxContracts.TUNED_SNAPSHOT_REMOTE_PATH;

  /** Default RAM-disk snapshot path on the robot for live {@link Mode#TUNING} diffs. */
  public static final Path DEFAULT_TMP_TUNED_SNAPSHOT_PATH =
      Path.of(DEFAULT_TMP_TUNED_SNAPSHOT_REMOTE_PATH);

  /**
   * Topic prefix used when publishing {@link Tunable} parameters and table cells in TUNING mode.
   */
  public static final String TUNING_TOPIC_PREFIX = "/FluxFig/Tuning/";

  /** Unified canonical set of normalized structural/hardware parameter keys. */
  public static final Set<String> STRUCTURAL_PARAMETER_KEYS =
      FluxFigTuning.STRUCTURAL_PARAMETER_KEYS;

  /** Canonical set of normalized structural columns in {@code mechanisms.csv}. */
  public static final Set<String> STRUCTURAL_MECHANISM_COLUMNS =
      FluxFigTuning.STRUCTURAL_MECHANISM_COLUMNS;

  /** Canonical set of normalized structural columns in {@code swerve_modules.csv}. */
  public static final Set<String> STRUCTURAL_SWERVE_COLUMNS =
      FluxFigTuning.STRUCTURAL_SWERVE_COLUMNS;

  /**
   * Returns true if {@code key} is a structural parameter locked out of live tuning &amp; presets.
   */
  public static boolean isStructuralParameterKey(String key) {
    return STRUCTURAL_PARAMETER_KEYS.contains(FluxFigCsvCodec.normalizeIdentifier(key));
  }

  /** Returns true if {@code key} is locked out of behavioral presets (unified with structural). */
  public static boolean isHardwareTopologyParameterKey(String key) {
    return isStructuralParameterKey(key);
  }

  /** Operating mode for {@link FluxFig}: locked {@link #PRODUCTION} vs. live {@link #TUNING}. */
  public enum Mode {
    PRODUCTION,
    TUNING
  }

  /** Optional default value annotation for record components bound via {@link #bindTable}. */
  @Retention(RetentionPolicy.RUNTIME)
  @Target({ElementType.RECORD_COMPONENT, ElementType.PARAMETER})
  public @interface DefaultValue {
    String value();
  }

  /** Marks a record component in a relational table as dashboard-tunable in {@link Mode#TUNING}. */
  @Retention(RetentionPolicy.RUNTIME)
  @Target({ElementType.RECORD_COMPONENT, ElementType.PARAMETER})
  public @interface Tunable {}

  /** Marks the record component that uniquely identifies a row within a robot profile. */
  @Retention(RetentionPolicy.RUNTIME)
  @Target({ElementType.RECORD_COMPONENT, ElementType.PARAMETER})
  public @interface RowKey {}

  /** Pure-Java Port bridging {@link Mode#TUNING} to NetworkTables or an in-memory test double. */
  public interface TuningBackend {
    void publish(String topic, String value);

    Optional<String> read(String topic);
  }

  /** Built-in thread-safe in-memory {@link TuningBackend} for unit tests and desktop harnesses. */
  public static final class InMemoryTuningBackend implements TuningBackend {
    private final Map<String, String> topics = new LinkedHashMap<>();

    @Override
    public synchronized void publish(String topic, String value) {
      topics.put(topic, value);
    }

    @Override
    public synchronized Optional<String> read(String topic) {
      return Optional.ofNullable(topics.get(topic));
    }

    public synchronized void putFromDashboard(String topic, Object newValue) {
      String fullTopic =
          topic.startsWith(TUNING_TOPIC_PREFIX) ? topic : TUNING_TOPIC_PREFIX + topic;
      topics.put(fullTopic, String.valueOf(newValue));
    }

    public synchronized Map<String, String> getPublishedTopics() {
      return Collections.unmodifiableMap(new LinkedHashMap<>(topics));
    }
  }

  /** Parsed contents of {@code deploy/configs/active-profile.txt} written by {@code FluxTray}. */
  public record ActiveProfileDirective(
      String profile, Mode mode, String expectedConfigSha256, String channel, String preset) {
    public ActiveProfileDirective(String profile, Mode mode, String expectedConfigSha256) {
      this(
          profile,
          mode,
          expectedConfigSha256,
          mode == Mode.TUNING ? "EXPERIMENTAL" : "STABLE",
          mode == Mode.TUNING ? "live-tuning" : "STABLE");
    }
  }

  /** Typed specification of one mechanism row from {@code mechanisms.csv}. */
  public record MechanismSpec(
      String robot,
      @RowKey String mechanism,
      int motorId,
      String canBus,
      double statorLimitAmps,
      double supplyLimitAmps,
      double slipCurrentAmps,
      String gravityType,
      @Tunable double kP,
      @Tunable double kI,
      @Tunable double kD,
      @Tunable double kS,
      @Tunable double kV,
      @Tunable double kA,
      @Tunable double kG,
      @Tunable double minPosRot,
      @Tunable double maxPosRot,
      @DefaultValue("-1") int followerMotorId,
      @DefaultValue("false") boolean invertFollower,
      @DefaultValue("false") boolean motorInverted,
      @DefaultValue("1.0") double gearRatio,
      @DefaultValue("0.0") double moiKgM2) {

    public MechanismSpec(
        String robot,
        String mechanism,
        int motorId,
        String canBus,
        double statorLimitAmps,
        double supplyLimitAmps,
        double slipCurrentAmps,
        String gravityType,
        double kP,
        double kI,
        double kD,
        double kS,
        double kV,
        double kA,
        double kG,
        double minPosRot,
        double maxPosRot,
        int followerMotorId,
        boolean invertFollower,
        boolean motorInverted,
        double gearRatio) {
      this(
          robot,
          mechanism,
          motorId,
          canBus,
          statorLimitAmps,
          supplyLimitAmps,
          slipCurrentAmps,
          gravityType,
          kP,
          kI,
          kD,
          kS,
          kV,
          kA,
          kG,
          minPosRot,
          maxPosRot,
          followerMotorId,
          invertFollower,
          motorInverted,
          gearRatio,
          0.0);
    }

    public MechanismSpec(
        String robot,
        String mechanism,
        int motorId,
        String canBus,
        double statorLimitAmps,
        double supplyLimitAmps,
        double slipCurrentAmps,
        String gravityType,
        double kP,
        double kI,
        double kD,
        double kS,
        double kV,
        double kA,
        double kG,
        double minPosRot,
        double maxPosRot,
        int followerMotorId,
        boolean invertFollower) {
      this(
          robot,
          mechanism,
          motorId,
          canBus,
          statorLimitAmps,
          supplyLimitAmps,
          slipCurrentAmps,
          gravityType,
          kP,
          kI,
          kD,
          kS,
          kV,
          kA,
          kG,
          minPosRot,
          maxPosRot,
          followerMotorId,
          invertFollower,
          false,
          1.0,
          0.0);
    }

    public MechanismSpec(
        String robot,
        String mechanism,
        int motorId,
        String canBus,
        double statorLimitAmps,
        double supplyLimitAmps,
        double slipCurrentAmps,
        String gravityType,
        double kP,
        double kI,
        double kD,
        double kS,
        double kV,
        double kA,
        double kG,
        double minPosRot,
        double maxPosRot) {
      this(
          robot,
          mechanism,
          motorId,
          canBus,
          statorLimitAmps,
          supplyLimitAmps,
          slipCurrentAmps,
          gravityType,
          kP,
          kI,
          kD,
          kS,
          kV,
          kA,
          kG,
          minPosRot,
          maxPosRot,
          -1,
          false,
          false,
          1.0,
          0.0);
    }

    public MechanismSpec withCanBus(String resolvedCanBus) {
      if (canBus.equals(resolvedCanBus)) {
        return this;
      }
      return new MechanismSpec(
          robot,
          mechanism,
          motorId,
          resolvedCanBus,
          statorLimitAmps,
          supplyLimitAmps,
          slipCurrentAmps,
          gravityType,
          kP,
          kI,
          kD,
          kS,
          kV,
          kA,
          kG,
          minPosRot,
          maxPosRot,
          followerMotorId,
          invertFollower,
          motorInverted,
          gearRatio,
          moiKgM2);
    }
  }

  public record CameraSpec(
      String robot,
      @RowKey String cameraName,
      int portIndex,
      double xMeters,
      double yMeters,
      double zMeters,
      double rollDeg,
      double pitchDeg,
      double yawDeg,
      @Tunable double stdDevScalar) {}

  public record BatterySpec(
      @RowKey String batteryName,
      String qrCode,
      int purchaseYear,
      double nominalRintMilliOhms,
      double maxAllowedRintMilliOhms) {}

  /** Typed specification of one AprilTag layout row from {@code apriltags.csv}. */
  public record AprilTagSpec(
      @RowKey int id,
      double xMeters,
      double yMeters,
      double zMeters,
      double rollDeg,
      double pitchDeg,
      double yawDeg) {}

  public record ReleaseEntry(
      @RowKey String version, String configSha256, String timestamp, String author, String notes) {}

  record OverrideKey(String profile, String key) {}

  record TableCellOverrideKey(String tableName, String profile, String rowKey, String column) {}

  private final FluxFigStore store;
  private final FluxFigTuning tuning;

  public FluxFig(Path configDir) {
    this.store = new FluxFigStore(configDir);
    this.tuning = new FluxFigTuning();
    reload();
  }

  private FluxFig(Path configDir, Map<String, String> inMemoryCsvFiles, String activeProfile) {
    this.store = new FluxFigStore(configDir);
    this.tuning = new FluxFigTuning();
    this.store.activeProfile = FluxFigCsvCodec.normalizeProfileHeader(activeProfile);
    this.store.loadFromCsvMapInternal(inMemoryCsvFiles);
    this.store.initialized = true;
  }

  private FluxFig(Path configDir, String activeProfile, boolean ignoreDirective) {
    this.store = new FluxFigStore(configDir);
    this.tuning = new FluxFigTuning();
    if (activeProfile != null && !activeProfile.isBlank()) {
      this.store.activeProfile = FluxFigCsvCodec.normalizeProfileHeader(activeProfile);
    }
    this.store.reload(this, this.tuning, ignoreDirective);
  }

  static FluxFig boundToDirectoryFromCsvMap(
      Path targetConfigDir, Map<String, String> csvFiles, String activeProfile) {
    return new FluxFig(targetConfigDir, csvFiles, activeProfile);
  }

  public static FluxFig load(Path configDir) {
    return new FluxFig(configDir);
  }

  public static FluxFig load(Path configDir, String activeProfile) {
    FluxFig fig = new FluxFig(configDir);
    fig.setActiveProfile(activeProfile);
    return fig;
  }

  public static FluxFig loadBaseProfileIgnoringDirective(Path configDir, String profileName) {
    return new FluxFig(configDir, profileName, true);
  }

  public static FluxFig loadProduction(Path configDir, String activeProfile) {
    FluxFig fig = new FluxFig(configDir);
    fig.setActiveProfile(activeProfile);
    fig.tuning.lockProduction();
    return fig;
  }

  public static FluxFig loadTuning(
      Path configDir, String activeProfile, TuningBackend tuningBackend) {
    FluxFig fig = new FluxFig(configDir);
    fig.setActiveProfile(activeProfile);
    fig.enableTuning(tuningBackend);
    return fig;
  }

  public static FluxFig fromCsvMap(Map<String, String> csvFiles) {
    return new FluxFig(null, csvFiles, "DEFAULT");
  }

  public static FluxFig fromCsvMap(Map<String, String> csvFiles, String activeProfile) {
    return new FluxFig(null, csvFiles, activeProfile);
  }

  public static FluxFig fromEffectiveSnapshot(String snapshotText) {
    return FluxFigSnapshotCodec.parseEffectiveSnapshot(snapshotText);
  }

  public static String formatActiveProfileDirective(
      String profile, Mode mode, String configSha256) {
    return FluxFigSnapshotCodec.formatActiveProfileDirective(profile, mode, configSha256);
  }

  public static String formatActiveProfileDirective(
      String profile, Mode mode, String configSha256, String channel, String preset) {
    return FluxFigSnapshotCodec.formatActiveProfileDirective(
        profile, mode, configSha256, channel, preset);
  }

  public static ActiveProfileDirective parseActiveProfileDirective(String rawText) {
    return FluxFigSnapshotCodec.parseActiveProfileDirective(rawText);
  }

  public static String mergeBehavioralPresetParametersCsv(
      String baseParametersCsv, String presetCsv, String targetRobotProfile) {
    return FluxFigCsvCodec.mergeBehavioralPresetParametersCsv(
        baseParametersCsv, presetCsv, targetRobotProfile);
  }

  public static ReleaseEntry promoteSnapshotToDirectory(
      String snapshotText, Path targetConfigDir, String author, String customNotes)
      throws IOException {
    return FluxFigStore.promoteSnapshotToDirectory(
        snapshotText, targetConfigDir, author, customNotes, Clock.systemUTC());
  }

  public static ReleaseEntry promoteSnapshotToDirectory(
      String snapshotText, Path targetConfigDir, String author, String customNotes, Clock clock)
      throws IOException {
    return FluxFigStore.promoteSnapshotToDirectory(
        snapshotText, targetConfigDir, author, customNotes, clock);
  }

  FluxFigStore store() {
    return store;
  }

  void copyRegisteredTableSchemasFrom(Map<String, Class<? extends Record>> schemas) {
    store.registeredTableSchemas.putAll(schemas);
  }

  public synchronized void reload() {
    store.reload(this, tuning);
  }

  public synchronized boolean reloadIfChanged() {
    return store.reloadIfChanged(this, tuning);
  }

  public synchronized void onReload(Consumer<FluxFig> listener) {
    store.onReload(listener);
  }

  String resolveCanonicalParameterKey(String rawKey) {
    return store.resolveCanonicalParameterKey(rawKey);
  }

  public synchronized List<String> validateStrict() {
    return FluxFigQueries.validateStrict(this, store);
  }

  public synchronized Mode getMode() {
    return tuning.getMode();
  }

  public synchronized void setMode(Mode newMode) {
    tuning.setMode(this, newMode);
  }

  public synchronized void enableTuning(TuningBackend backend) {
    tuning.enableTuning(this, backend);
  }

  public synchronized void disableTuningAndDiscardOverrides() {
    tuning.disableTuningAndDiscardOverrides(this);
  }

  public synchronized void lockProductionOnFms(boolean isFmsAttached) {
    tuning.lockProductionOnFms(this, isFmsAttached);
  }

  public synchronized void setTmpTunedSnapshotPath(Path tmpSnapshotPath) {
    tuning.setTmpTunedSnapshotPath(tmpSnapshotPath);
  }

  public synchronized void writeTunedSnapshot(Path targetFile) throws IOException {
    tuning.writeTunedSnapshot(this, targetFile);
  }

  public synchronized void registerTunableParameters(String... keys) {
    tuning.registerTunableParameters(this, keys);
  }

  public synchronized void registerTunableTableCell(
      String tableName, String rowKey, String column) {
    tuning.registerTunableTableCell(this, tableName, rowKey, column);
  }

  public synchronized int pollTuning() {
    return tuning.pollTuning(this);
  }

  public synchronized void setTableCellOverride(
      String tableName, String rowKey, String column, Object value) {
    setTableCellOverride(tableName, store.activeProfile, rowKey, column, value);
  }

  public synchronized void setTableCellOverride(
      String tableName, String profile, String rowKey, String column, Object value) {
    tuning.assertMutableForOverride(
        "setTableCellOverride('" + tableName + "', '" + rowKey + "', '" + column + "')");
    setTableCellOverrideUnchecked(tableName, profile, rowKey, column, value);
  }

  void setTableCellOverrideUnchecked(
      String tableName, String profile, String rowKey, String column, Object value) {
    store.setTableCellOverrideUnchecked(tableName, profile, rowKey, column, value);
  }

  public synchronized void saveCameraSpecs(String robot, List<CameraSpec> updatedSpecs)
      throws IOException {
    FluxFigQueries.saveCameraSpecs(this, store, robot, updatedSpecs);
  }

  public synchronized void saveMechanismSpecs(String robot, List<MechanismSpec> updatedSpecs)
      throws IOException {
    FluxFigQueries.saveMechanismSpecs(this, store, robot, updatedSpecs);
  }

  public synchronized void saveBatterySpecs(List<BatterySpec> updatedBatteries) throws IOException {
    FluxFigQueries.saveBatterySpecs(this, store, updatedBatteries);
  }

  public synchronized void persistOverridesToCsv() throws IOException {
    store.persistOverridesToCsv(this, false);
  }

  public synchronized ReleaseEntry recordRelease(String version, String author, String notes)
      throws IOException {
    return store.recordRelease(this, version, author, notes, Clock.systemUTC());
  }

  public synchronized ReleaseEntry recordRelease(
      String version, String author, String notes, Clock clock) throws IOException {
    return store.recordRelease(this, version, author, notes, clock);
  }

  public synchronized void setActiveProfile(String profile) {
    store.activeProfile = FluxFigCsvCodec.normalizeProfileHeader(profile);
    if (tuning.getMode() == Mode.TUNING && tuning.hasBackend()) {
      tuning.publishRegisteredTunableParameters(this);
    }
  }

  public synchronized String getActiveProfile() {
    return store.activeProfile;
  }

  public synchronized String getConfigSha256() {
    return store.configSha256;
  }

  public synchronized void setOverride(String key, Object value) {
    setOverride(store.activeProfile, key, value);
  }

  public synchronized void setOverride(String profile, String key, Object value) {
    tuning.assertMutableForOverride("setOverride('" + profile + "', '" + key + "')");
    setOverrideUnchecked(profile, key, value);
  }

  void setOverrideUnchecked(String profile, String key, Object value) {
    store.setOverrideUnchecked(profile, key, value);
  }

  public synchronized void clearOverrides() {
    store.clearOverrides();
  }

  public synchronized boolean isDirectiveIgnored() {
    return store.directiveIgnored;
  }

  public synchronized boolean isModified() {
    return !store.getModifiedDiff().isEmpty();
  }

  public synchronized Map<String, String> getModifiedDiff() {
    return store.getModifiedDiff();
  }

  Optional<String> resolveTableCellFromCsvOnly(
      String tableName, String profile, String rowKey, String column) {
    return FluxFigRecordBinder.resolveTableCellFromCsvOnly(
        store.relationalTables, tableName, profile, rowKey, column);
  }

  public synchronized Optional<ReleaseEntry> getMatchingRelease() {
    return FluxFigQueries.getMatchingRelease(store);
  }

  public synchronized List<ReleaseEntry> getReleases() {
    return Collections.unmodifiableList(store.releases);
  }

  public synchronized String getEffectiveVersion() {
    return FluxFigQueries.getEffectiveVersion(this, store);
  }

  public synchronized String getEffectiveSnapshot() {
    return FluxFigSnapshotCodec.formatEffectiveSnapshot(
        this,
        tuning.getMode(),
        getEffectiveVersion(),
        store.configSha256,
        store.activeProfile,
        store.runtimeOverrides,
        store.tableCellOverrides,
        store.rawCsvFiles);
  }

  public synchronized boolean hasParameter(String key) {
    return store.resolveEffectiveParameter(store.activeProfile, key).isPresent();
  }

  public synchronized boolean hasParameter(String profile, String key) {
    return store.resolveEffectiveParameter(profile, key).isPresent();
  }

  public synchronized String getString(String key) {
    return store
        .resolveEffectiveParameter(store.activeProfile, key)
        .orElseThrow(() -> new IllegalArgumentException("Missing FluxFig key: " + key));
  }

  Optional<String> resolveEffectiveParameter(String profile, String key) {
    return store.resolveEffectiveParameter(profile, key);
  }

  Optional<String> resolveFromCsvOnly(String profile, String key) {
    return store.resolveFromCsvOnly(profile, key);
  }

  static List<String> buildProfileHierarchy(String profile) {
    return FluxFigQueries.buildProfileHierarchy(profile);
  }

  public synchronized double getDouble(String key) {
    return FluxFigQueries.getDouble(this, store, key);
  }

  public synchronized int getInt(String key) {
    return FluxFigQueries.getInt(this, store, key);
  }

  public synchronized boolean getBoolean(String key) {
    return FluxFigQueries.getBoolean(this, store, key);
  }

  public synchronized Set<String> getTableNames() {
    return Collections.unmodifiableSet(store.relationalTables.keySet());
  }

  public synchronized List<Map<String, String>> getTable(String tableName) {
    return getTableWithCellOverrides(tableName);
  }

  List<Map<String, String>> getTableWithCellOverrides(String tableName) {
    return store.getTableWithCellOverrides(tableName);
  }

  public synchronized <T extends Record> List<T> getTable(String tableName, Class<T> recordClass) {
    return bindTable(tableName, recordClass);
  }

  public synchronized <T extends Record> List<T> getTable(
      String tableName, String profile, Class<T> recordClass) {
    return bindTable(tableName, profile, recordClass);
  }

  public synchronized List<Map<String, String>> getTableForProfile(
      String tableName, String profile) {
    return FluxFigRecordBinder.resolveTableForProfile(
        store.relationalTables, store.tableCellOverrides, tableName, profile);
  }

  public synchronized <T extends Record> void registerTableSchema(
      String tableName, Class<T> recordClass) {
    String cleanTable = FluxFigCsvCodec.stripCsvExtension(tableName).toLowerCase(Locale.ROOT);
    store.registeredTableSchemas.put(cleanTable, Objects.requireNonNull(recordClass));
  }

  public synchronized <T extends Record> List<T> bindTable(String tableName, Class<T> recordClass) {
    return FluxFigQueries.bindTable(this, store, tuning, tableName, null, recordClass);
  }

  public synchronized <T extends Record> List<T> bindTable(
      String tableName, String profile, Class<T> recordClass) {
    return FluxFigQueries.bindTable(this, store, tuning, tableName, profile, recordClass);
  }

  public synchronized <T extends Record> Optional<T> getRowByKey(
      String tableName, Object rowKey, Class<T> recordClass) {
    return getRowByKey(tableName, store.activeProfile, rowKey, recordClass);
  }

  public synchronized <T extends Record> Optional<T> getRowByKey(
      String tableName, String profile, Object rowKey, Class<T> recordClass) {
    return FluxFigRecordBinder.findRowByKey(
        bindTable(tableName, profile, recordClass), rowKey, recordClass);
  }

  public synchronized <T extends Record> T getRequiredRowByKey(
      String tableName, Object rowKey, Class<T> recordClass) {
    return FluxFigQueries.getRequiredRowByKey(this, store, tableName, rowKey, recordClass);
  }

  public synchronized <T extends Record> T interpolateTable(
      String tableName, String xColumn, double xValue, Class<T> recordClass) {
    return interpolateTable(tableName, store.activeProfile, xColumn, xValue, recordClass);
  }

  public synchronized <T extends Record> T interpolateTable(
      String tableName, String profile, String xColumn, double xValue, Class<T> recordClass) {
    return FluxFigRecordBinder.interpolateRows(
        tableName,
        profile,
        bindTable(tableName, profile, recordClass),
        xColumn,
        xValue,
        recordClass);
  }

  public synchronized MechanismSpec getMechanismSpec(String mechanism) {
    return getMechanismSpec(store.activeProfile, mechanism);
  }

  public synchronized boolean hasMechanismSpec(String robotOrProfile, String mechanism) {
    return FluxFigQueries.hasMechanismSpec(store, robotOrProfile, mechanism);
  }

  public synchronized MechanismSpec getMechanismSpec(String robotOrProfile, String mechanism) {
    return FluxFigQueries.getMechanismSpec(store, robotOrProfile, mechanism);
  }

  String resolveEffectiveCanBus(String robotOrProfile, String rawBus) {
    return store.resolveEffectiveCanBus(robotOrProfile, rawBus);
  }

  public synchronized List<CameraSpec> getCamerasForActiveProfile() {
    return getCamerasForRobot(store.activeProfile);
  }

  public synchronized List<CameraSpec> getCamerasForRobot(String robotOrProfile) {
    return FluxFigQueries.getCamerasForRobot(store, robotOrProfile);
  }

  public synchronized Map<String, BatterySpec> getBatteries() {
    return Collections.unmodifiableMap(store.batterySpecs);
  }

  public synchronized List<AprilTagSpec> getAprilTags() {
    return Collections.unmodifiableList(new ArrayList<>(store.aprilTagSpecs));
  }
}
