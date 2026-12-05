package frc.lib.fluxfig;

import frc.lib.fluxfig.FluxFig.ActiveProfileDirective;
import frc.lib.fluxfig.FluxFig.AprilTagSpec;
import frc.lib.fluxfig.FluxFig.BatterySpec;
import frc.lib.fluxfig.FluxFig.CameraSpec;
import frc.lib.fluxfig.FluxFig.MechanismSpec;
import frc.lib.fluxfig.FluxFig.Mode;
import frc.lib.fluxfig.FluxFig.OverrideKey;
import frc.lib.fluxfig.FluxFig.ReleaseEntry;
import frc.lib.fluxfig.FluxFig.TableCellOverrideKey;
import java.io.IOException;
import java.lang.reflect.RecordComponent;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.time.Clock;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Objects;
import java.util.Optional;
import java.util.function.Consumer;
import java.util.stream.Stream;

/**
 * Package-private configuration store managing disk loading, atomic validated reloads, built-in
 * spec hydration, CSV persistence, release tracking, and snapshot promotion for {@link FluxFig}.
 */
final class FluxFigStore {

  final Path configDir;
  final Map<String, String> rawCsvFiles = new LinkedHashMap<>();
  final Map<String, List<String>> parameterHeaders = new LinkedHashMap<>();
  final Map<String, String> parameterKeySourceFile = new LinkedHashMap<>();
  final Map<String, String> parameterCanonicalKeys = new LinkedHashMap<>();
  final Map<String, Map<String, String>> parameterTable = new LinkedHashMap<>();
  final Map<String, List<Map<String, String>>> relationalTables = new LinkedHashMap<>();
  final Map<OverrideKey, String> runtimeOverrides = new LinkedHashMap<>();
  final Map<TableCellOverrideKey, String> tableCellOverrides = new LinkedHashMap<>();
  final Map<String, Class<? extends Record>> registeredTableSchemas = new LinkedHashMap<>();
  final Map<String, MechanismSpec> mechanismSpecs = new LinkedHashMap<>();
  final List<MechanismSpec> allMechanismRows = new ArrayList<>();
  final List<CameraSpec> cameraSpecs = new ArrayList<>();
  final Map<String, BatterySpec> batterySpecs = new LinkedHashMap<>();
  final List<BatterySpec> allBatteryRows = new ArrayList<>();
  final List<AprilTagSpec> aprilTagSpecs = new ArrayList<>();
  final List<ReleaseEntry> releases = new ArrayList<>();
  final List<String> csvParseErrors = new ArrayList<>();
  final List<String> parseErrors = new ArrayList<>();
  final List<Consumer<FluxFig>> reloadListeners = new ArrayList<>();

  String activeProfile = "DEFAULT";
  String configSha256 = "00000000";
  long lastObservedDiskFingerprint = 0L;
  boolean initialized = false;
  boolean directiveIgnored = false;

  FluxFigStore(Path configDir) {
    this.configDir = configDir;
  }

  void reload(FluxFig owner, FluxFigTuning tuning) {
    reload(owner, tuning, false);
  }

  void reload(FluxFig owner, FluxFigTuning tuning, boolean ignoreDirective) {
    if (configDir == null) {
      throw new IllegalStateException("Cannot reload from disk on an in-memory FluxFig instance");
    }
    try {
      if (!Files.isDirectory(configDir)) {
        throw new IOException("Config directory does not exist: " + configDir);
      }
      List<Path> csvFiles;
      try (Stream<Path> stream = Files.list(configDir)) {
        csvFiles =
            stream
                .filter(Files::isRegularFile)
                .filter(p -> p.getFileName().toString().toLowerCase(Locale.ROOT).endsWith(".csv"))
                .sorted(Comparator.comparing(p -> p.getFileName().toString()))
                .toList();
      }

      Map<String, String> loadedFiles = new LinkedHashMap<>();
      for (Path csvPath : csvFiles) {
        String fileName = csvPath.getFileName().toString();
        String content = Files.readString(csvPath, StandardCharsets.UTF_8);
        loadedFiles.put(fileName, content);
      }

      ActiveProfileDirective directive = null;
      if (!ignoreDirective) {
        Path activeProfilePath = configDir.resolve(FluxFig.ACTIVE_PROFILE_FILE);
        if (Files.isRegularFile(activeProfilePath)) {
          directive =
              FluxFigSnapshotCodec.parseActiveProfileDirective(
                  Files.readString(activeProfilePath, StandardCharsets.UTF_8));
        }
      }

      String candidateProfile =
          (directive != null && !directive.profile().isEmpty())
              ? directive.profile()
              : this.activeProfile;
      FluxFig candidate = FluxFig.fromCsvMap(loadedFiles, candidateProfile);
      candidate.copyRegisteredTableSchemasFrom(this.registeredTableSchemas);

      if (directive != null
          && !directive.expectedConfigSha256().isEmpty()
          && !directive.expectedConfigSha256().equalsIgnoreCase(candidate.getConfigSha256())) {
        throw new IllegalStateException(
            "active-profile.txt ConfigSHA256 mismatch: expected '"
                + directive.expectedConfigSha256()
                + "' but loaded CSVs computed '"
                + candidate.getConfigSha256()
                + "'");
      }

      if (initialized) {
        List<String> errors = candidate.validateStrict();
        if (!errors.isEmpty()) {
          throw new IllegalStateException(
              "Reload rejected: candidate CSVs failed strict safety validation ("
                  + errors.size()
                  + " errors): "
                  + errors);
        }
      }

      runtimeOverrides.clear();
      tableCellOverrides.clear();
      tuning.clearBoundTopics();

      loadFromCsvMapInternal(loadedFiles);

      if (ignoreDirective) {
        tuning.setMode(owner, Mode.PRODUCTION);
      } else if (directive != null) {
        if (!directive.profile().isEmpty()) {
          this.activeProfile = directive.profile();
        }
        boolean blockedByProductionLock =
            tuning.isProductionLocked() && directive.mode() == Mode.TUNING;
        if (!tuning.isFmsLocked() && !blockedByProductionLock) {
          tuning.setMode(owner, directive.mode());
        }
      }

      this.directiveIgnored = ignoreDirective;
      this.initialized = true;
      this.lastObservedDiskFingerprint = computeDiskFingerprint();
      if (tuning.getMode() == Mode.TUNING && tuning.hasBackend()) {
        tuning.publishRegisteredTunableParameters(owner);
      }
      for (Consumer<FluxFig> listener : reloadListeners) {
        listener.accept(owner);
      }
    } catch (IOException e) {
      throw new IllegalStateException("Failed to load FluxFig CSVs from " + configDir, e);
    }
  }

  boolean reloadIfChanged(FluxFig owner, FluxFigTuning tuning) {
    if (configDir == null || !Files.isDirectory(configDir)) {
      return false;
    }
    long currentFingerprint = computeDiskFingerprint();
    if (currentFingerprint != lastObservedDiskFingerprint) {
      reload(owner, tuning);
      return true;
    }
    return false;
  }

  void onReload(Consumer<FluxFig> listener) {
    reloadListeners.add(Objects.requireNonNull(listener));
  }

  long computeDiskFingerprint() {
    if (configDir == null || !Files.isDirectory(configDir)) {
      return 0L;
    }
    long hash = 1125899906842597L;
    try (Stream<Path> s = Files.list(configDir)) {
      for (Path p :
          s.filter(Files::isRegularFile)
              .filter(f -> {
                String n = f.getFileName().toString().toLowerCase(Locale.ROOT);
                return n.endsWith(".csv") || n.equals(FluxFig.ACTIVE_PROFILE_FILE);
              })
              .sorted(Comparator.comparing(f -> f.getFileName().toString()))
              .toList()) {
        hash = 31L * hash + p.getFileName().toString().hashCode();
        hash = 31L * hash + Files.getLastModifiedTime(p).toMillis();
        hash = 31L * hash + Files.size(p);
      }
    } catch (IOException ignored) {
    }
    return hash;
  }

  void loadFromCsvMapInternal(Map<String, String> filesMap) {
    rawCsvFiles.clear();
    parameterHeaders.clear();
    parameterKeySourceFile.clear();
    parameterCanonicalKeys.clear();
    parameterTable.clear();
    relationalTables.clear();
    mechanismSpecs.clear();
    allMechanismRows.clear();
    cameraSpecs.clear();
    batterySpecs.clear();
    allBatteryRows.clear();
    aprilTagSpecs.clear();
    releases.clear();
    csvParseErrors.clear();
    parseErrors.clear();

    List<String> sortedFileNames = new ArrayList<>(filesMap.keySet());
    sortedFileNames.sort(Comparator.naturalOrder());

    for (String rawName : sortedFileNames) {
      String tableName = FluxFigCsvCodec.stripCsvExtension(rawName);
      String fileName =
          rawName.toLowerCase(Locale.ROOT).endsWith(".csv") ? rawName : rawName + ".csv";
      String normalizedContent = FluxFigCsvCodec.normalizeLineEndings(filesMap.get(rawName));
      rawCsvFiles.put(fileName, normalizedContent);
      FluxFigCsvCodec.parseAndClassifyCsv(
          tableName,
          normalizedContent,
          parameterHeaders,
          parameterCanonicalKeys,
          parameterKeySourceFile,
          parameterTable,
          relationalTables,
          csvParseErrors);
    }

    hydrateBuiltInSpecs();
    this.configSha256 = FluxFigCsvCodec.computeConfigSha256(rawCsvFiles);
  }

  String resolveCanonicalParameterKey(String rawKey) {
    if (rawKey == null) {
      return "";
    }
    String trimmed = rawKey.trim();
    if (parameterTable.containsKey(trimmed)) {
      return trimmed;
    }
    String norm = FluxFigCsvCodec.normalizeIdentifier(trimmed);
    return parameterCanonicalKeys.getOrDefault(norm, trimmed);
  }

  void hydrateBuiltInSpecs() {
    mechanismSpecs.clear();
    allMechanismRows.clear();
    cameraSpecs.clear();
    batterySpecs.clear();
    allBatteryRows.clear();
    aprilTagSpecs.clear();
    releases.clear();

    for (MechanismSpec rawSpec :
        FluxFigRecordBinder.bindRowsToRecord(
            "mechanisms.csv",
            getTableWithCellOverrides("mechanisms"),
            MechanismSpec.class,
            true,
            parseErrors)) {
      MechanismSpec spec =
          new MechanismSpec(
              FluxFigCsvCodec.normalizeProfileHeader(rawSpec.robot()),
              rawSpec.mechanism(),
              rawSpec.motorId(),
              rawSpec.canBus(),
              rawSpec.statorLimitAmps(),
              rawSpec.supplyLimitAmps(),
              rawSpec.slipCurrentAmps(),
              rawSpec.gravityType(),
              rawSpec.kP(),
              rawSpec.kI(),
              rawSpec.kD(),
              rawSpec.kS(),
              rawSpec.kV(),
              rawSpec.kA(),
              rawSpec.kG(),
              rawSpec.minPosRot(),
              rawSpec.maxPosRot(),
              rawSpec.followerMotorId(),
              rawSpec.invertFollower(),
              rawSpec.motorInverted(),
              rawSpec.gearRatio(),
              rawSpec.moiKgM2());
      allMechanismRows.add(spec);
      mechanismSpecs.put(spec.robot() + ":" + spec.mechanism(), spec);
    }

    for (CameraSpec cam :
        FluxFigRecordBinder.bindRowsToRecord(
            "cameras.csv",
            getTableWithCellOverrides("cameras"),
            CameraSpec.class,
            true,
            parseErrors)) {
      cameraSpecs.add(
          new CameraSpec(
              FluxFigCsvCodec.normalizeProfileHeader(cam.robot()),
              cam.cameraName(),
              cam.portIndex(),
              cam.xMeters(),
              cam.yMeters(),
              cam.zMeters(),
              cam.rollDeg(),
              cam.pitchDeg(),
              cam.yawDeg(),
              cam.stdDevScalar()));
    }

    for (BatterySpec bat :
        FluxFigRecordBinder.bindRowsToRecord(
            "batteries.csv",
            getTableWithCellOverrides("batteries"),
            BatterySpec.class,
            true,
            parseErrors)) {
      allBatteryRows.add(bat);
      batterySpecs.put(bat.batteryName(), bat);
    }

    for (AprilTagSpec tag :
        FluxFigRecordBinder.bindRowsToRecord(
            "apriltags.csv",
            getTableWithCellOverrides("apriltags"),
            AprilTagSpec.class,
            true,
            parseErrors)) {
      aprilTagSpecs.add(tag);
    }

    for (ReleaseEntry rel :
        FluxFigRecordBinder.bindRowsToRecord(
            "releases.csv",
            getTableWithCellOverrides("releases"),
            ReleaseEntry.class,
            true,
            parseErrors)) {
      releases.add(rel);
    }
  }

  List<Map<String, String>> getTableWithCellOverrides(String tableName) {
    return FluxFigRecordBinder.resolveTableWithCellOverrides(
        relationalTables, tableCellOverrides, tableName);
  }

  void setOverrideUnchecked(String profile, String key, Object value) {
    String trimmedKey = key.trim();
    String normProf = FluxFigCsvCodec.normalizeProfileHeader(profile);

    int colonIdx = trimmedKey.indexOf(':');
    int dotIdx = trimmedKey.lastIndexOf('.');
    if (colonIdx > 0 && dotIdx > colonIdx) {
      String candidateTable =
          FluxFigCsvCodec.stripCsvExtension(trimmedKey.substring(0, colonIdx))
              .toLowerCase(Locale.ROOT);
      if (relationalTables.containsKey(candidateTable)) {
        String rowKey = trimmedKey.substring(colonIdx + 1, dotIdx).trim();
        String col = trimmedKey.substring(dotIdx + 1).trim();
        setTableCellOverrideUnchecked(candidateTable, normProf, rowKey, col, value);
        return;
      }
    }

    String canonicalKey = resolveCanonicalParameterKey(trimmedKey);
    if (dotIdx > 0 && !parameterTable.containsKey(canonicalKey)) {
      String prefix = trimmedKey.substring(0, dotIdx).trim();
      String field = trimmedKey.substring(dotIdx + 1).trim();
      if (hasMechanismWithName(normProf, prefix) && isMechanismSpecField(field)) {
        setTableCellOverrideUnchecked("mechanisms", normProf, prefix, field, value);
        return;
      }
    }

    runtimeOverrides.put(new OverrideKey(normProf, canonicalKey), String.valueOf(value));
  }

  void setTableCellOverrideUnchecked(
      String tableName, String profile, String rowKey, String column, Object value) {
    String cleanTable = FluxFigCsvCodec.stripCsvExtension(tableName).toLowerCase(Locale.ROOT);
    String normProf = FluxFigCsvCodec.normalizeProfileHeader(profile);
    tableCellOverrides.put(
        new TableCellOverrideKey(cleanTable, normProf, rowKey.trim(), column.trim()),
        String.valueOf(value).trim());
    if ("mechanisms".equals(cleanTable)
        || "cameras".equals(cleanTable)
        || "batteries".equals(cleanTable)
        || "apriltags".equals(cleanTable)) {
      parseErrors.clear();
      hydrateBuiltInSpecs();
    }
  }

  private boolean hasMechanismWithName(String profile, String mechanismName) {
    for (String p : FluxFig.buildProfileHierarchy(profile)) {
      for (MechanismSpec m : allMechanismRows) {
        if (m.robot().equalsIgnoreCase(p) && m.mechanism().equalsIgnoreCase(mechanismName)) {
          return true;
        }
      }
    }
    return false;
  }

  private static boolean isMechanismSpecField(String fieldName) {
    String norm = FluxFigCsvCodec.normalizeIdentifier(fieldName);
    for (RecordComponent rc : MechanismSpec.class.getRecordComponents()) {
      if (FluxFigCsvCodec.normalizeIdentifier(rc.getName()).equals(norm)) {
        return true;
      }
    }
    return false;
  }

  void clearOverrides() {
    boolean hadTableOverrides = !tableCellOverrides.isEmpty();
    runtimeOverrides.clear();
    tableCellOverrides.clear();
    if (hadTableOverrides) {
      parseErrors.clear();
      hydrateBuiltInSpecs();
    }
  }

  Map<String, String> getModifiedDiff() {
    Map<String, String> diffs = new LinkedHashMap<>();
    for (Map.Entry<OverrideKey, String> entry : runtimeOverrides.entrySet()) {
      String prof = entry.getKey().profile();
      String key = entry.getKey().key();
      String baseVal = resolveFromCsvOnly(prof, key).orElse("<unset>");
      if (!baseVal.equals(entry.getValue())) {
        diffs.put(prof + "." + key, baseVal + " -> " + entry.getValue());
      }
    }
    for (Map.Entry<TableCellOverrideKey, String> entry : tableCellOverrides.entrySet()) {
      TableCellOverrideKey tk = entry.getKey();
      String baseVal =
          FluxFigRecordBinder.resolveTableCellFromCsvOnly(
                  relationalTables, tk.tableName(), tk.profile(), tk.rowKey(), tk.column())
              .orElse("<unset>");
      if (!baseVal.equals(entry.getValue())) {
        diffs.put(
            FluxFigSnapshotCodec.formatTableOverrideKey(tk), baseVal + " -> " + entry.getValue());
      }
    }
    return Collections.unmodifiableMap(diffs);
  }

  Optional<String> resolveEffectiveParameter(String profile, String key) {
    String canonicalKey = resolveCanonicalParameterKey(key);
    Map<String, String> row = parameterTable.getOrDefault(canonicalKey, Collections.emptyMap());
    for (String candidateProfile : FluxFig.buildProfileHierarchy(profile)) {
      OverrideKey ok = new OverrideKey(candidateProfile, canonicalKey);
      if (runtimeOverrides.containsKey(ok)) {
        return Optional.of(runtimeOverrides.get(ok));
      }
      if (row.containsKey(candidateProfile)) {
        return Optional.of(row.get(candidateProfile));
      }
    }
    return Optional.empty();
  }

  Optional<String> resolveFromCsvOnly(String profile, String key) {
    String canonicalKey = resolveCanonicalParameterKey(key);
    Map<String, String> row = parameterTable.getOrDefault(canonicalKey, Collections.emptyMap());
    for (String candidateProfile : FluxFig.buildProfileHierarchy(profile)) {
      if (row.containsKey(candidateProfile)) {
        return Optional.of(row.get(candidateProfile));
      }
    }
    return Optional.empty();
  }

  String resolveEffectiveCanBus(String robotOrProfile, String rawBus) {
    if (rawBus == null || rawBus.isEmpty()) {
      return rawBus;
    }
    if (rawBus.startsWith("$")) {
      String paramKey = rawBus.substring(1).trim();
      return resolveEffectiveParameter(robotOrProfile, paramKey).orElse(rawBus);
    }

    String normBus = FluxFigCsvCodec.normalizeIdentifier(rawBus);
    String controller = resolveEffectiveParameter(robotOrProfile, "controllerProfile").orElse("");
    boolean isRoboRioFallback =
        controller.toUpperCase(Locale.ROOT).contains("ROBORIO")
            || FluxFigCsvCodec.normalizeProfileHeader(robotOrProfile)
                .toLowerCase(Locale.ROOT)
                .contains("roborio");

    if ("cans0".equals(normBus)) {
      Optional<String> swerveBus =
          resolveEffectiveParameter(robotOrProfile, "swerveCanBus")
              .or(() -> resolveEffectiveParameter(robotOrProfile, "driveCanBus"));
      if (swerveBus.isPresent() && !swerveBus.get().isBlank()) {
        return swerveBus.get();
      }
      if (isRoboRioFallback) {
        return "Drivetrain";
      }
    } else if ("cans2".equals(normBus)) {
      Optional<String> mechBus = resolveEffectiveParameter(robotOrProfile, "mechCanBus");
      if (mechBus.isPresent() && !mechBus.get().isBlank()) {
        return mechBus.get();
      }
      if (isRoboRioFallback) {
        return "Mech";
      }
    } else if ("cans4".equals(normBus)) {
      Optional<String> auxBus = resolveEffectiveParameter(robotOrProfile, "auxCanBus");
      if (auxBus.isPresent() && !auxBus.get().isBlank()) {
        return auxBus.get();
      }
      if (isRoboRioFallback) {
        return "rio";
      }
    }
    return rawBus;
  }

  void persistOverridesToCsv(FluxFig owner, boolean forceWriteMissingFiles) throws IOException {
    if (runtimeOverrides.isEmpty() && tableCellOverrides.isEmpty() && !forceWriteMissingFiles) {
      return;
    }
    Map<String, String> candidateFiles =
        FluxFigTableSerializer.buildCandidateFilesWithOverridesApplied(
            owner,
            rawCsvFiles,
            runtimeOverrides,
            tableCellOverrides,
            parameterHeaders,
            parameterTable,
            parameterKeySourceFile);
    validateAndPersistCandidateFiles(candidateFiles);
    runtimeOverrides.clear();
    tableCellOverrides.clear();
  }

  void applyAndPersistTableUpdate(String fileName, String newCsvContent) throws IOException {
    Map<String, String> candidateFiles = new LinkedHashMap<>(rawCsvFiles);
    candidateFiles.put(fileName, FluxFigCsvCodec.normalizeLineEndings(newCsvContent));
    validateAndPersistCandidateFiles(candidateFiles);
  }

  void validateAndPersistCandidateFiles(Map<String, String> candidateFiles) throws IOException {
    FluxFig candidate = FluxFig.fromCsvMap(candidateFiles, activeProfile);
    candidate.copyRegisteredTableSchemasFrom(this.registeredTableSchemas);
    List<String> errors = candidate.validateStrict();
    if (!errors.isEmpty()) {
      throw new IllegalStateException(
          "Safety validation failed when updating CSV configuration ("
              + errors.size()
              + " errors): "
              + errors);
    }

    if (configDir != null) {
      Files.createDirectories(configDir);
      for (Map.Entry<String, String> entry : candidateFiles.entrySet()) {
        String existing = rawCsvFiles.get(entry.getKey());
        if (!entry.getValue().equals(existing)
            || !Files.isRegularFile(configDir.resolve(entry.getKey()))) {
          FluxFigCsvCodec.writeCsvFileAtomically(configDir, entry.getKey(), entry.getValue());
        }
      }
      loadFromCsvMapInternal(candidateFiles);
      this.initialized = true;
      this.lastObservedDiskFingerprint = computeDiskFingerprint();
    } else {
      loadFromCsvMapInternal(candidateFiles);
    }
  }

  ReleaseEntry recordRelease(
      FluxFig owner, String version, String author, String notes, Clock clock) throws IOException {
    List<String> errors = owner.validateStrict();
    if (!errors.isEmpty()) {
      throw new IllegalStateException(
          "Cannot record release on invalid configuration ("
              + errors.size()
              + " errors): "
              + errors);
    }
    String effectiveVersionTag =
        (version == null || version.isBlank() || "auto".equalsIgnoreCase(version.trim()))
            ? FluxFigSnapshotCodec.computeNextReleaseVersionTag(releases)
            : version.trim();
    String effectiveAuthor = (author == null || author.isBlank()) ? "flux-team" : author.trim();
    String effectiveNotes = (notes == null) ? "" : notes.trim();
    Clock effectiveClock = clock != null ? clock : Clock.systemUTC();
    String nowIso = effectiveClock.instant().toString();

    ReleaseEntry newEntry =
        new ReleaseEntry(
            effectiveVersionTag, configSha256, nowIso, effectiveAuthor, effectiveNotes);

    String serialized =
        FluxFigTableSerializer.serializeReleaseEntryCsv(
            rawCsvFiles.get("releases.csv"), owner.getTable("releases"), newEntry);
    applyAndPersistTableUpdate("releases.csv", serialized);
    return newEntry;
  }

  static ReleaseEntry promoteSnapshotToDirectory(
      String snapshotText, Path targetConfigDir, String author, String customNotes, Clock clock)
      throws IOException {
    FluxFig snapshotFig = FluxFig.fromEffectiveSnapshot(snapshotText);
    Map<String, String> diffMap = snapshotFig.getModifiedDiff();
    String autoDiffSummary = FluxFigSnapshotCodec.formatDiffSummary(diffMap);

    boolean targetExists = targetConfigDir != null && Files.isDirectory(targetConfigDir);
    boolean targetHasCsvs = false;
    if (targetExists) {
      try (Stream<Path> s = Files.list(targetConfigDir)) {
        targetHasCsvs =
            s.filter(Files::isRegularFile)
                .anyMatch(
                    p -> p.getFileName().toString().toLowerCase(Locale.ROOT).endsWith(".csv"));
      }
    }

    FluxFig targetFig;
    if (targetConfigDir == null) {
      targetFig =
          FluxFig.fromCsvMap(snapshotFig.store().rawCsvFiles, snapshotFig.getActiveProfile());
    } else if (targetExists && targetHasCsvs) {
      targetFig = new FluxFig(targetConfigDir);
      Map<String, String> baseFiles = new LinkedHashMap<>(targetFig.store().rawCsvFiles);
      for (Map.Entry<String, String> e : snapshotFig.store().rawCsvFiles.entrySet()) {
        baseFiles.putIfAbsent(e.getKey(), e.getValue());
      }
      targetFig.store().loadFromCsvMapInternal(baseFiles);
      targetFig.setActiveProfile(snapshotFig.getActiveProfile());
    } else {
      targetFig =
          FluxFig.boundToDirectoryFromCsvMap(
              targetConfigDir, snapshotFig.store().rawCsvFiles, snapshotFig.getActiveProfile());
    }

    for (Map.Entry<OverrideKey, String> ov : snapshotFig.store().runtimeOverrides.entrySet()) {
      targetFig.setOverrideUnchecked(ov.getKey().profile(), ov.getKey().key(), ov.getValue());
    }
    for (Map.Entry<TableCellOverrideKey, String> tov :
        snapshotFig.store().tableCellOverrides.entrySet()) {
      TableCellOverrideKey k = tov.getKey();
      targetFig.setTableCellOverrideUnchecked(
          k.tableName(), k.profile(), k.rowKey(), k.column(), tov.getValue());
    }

    targetFig.store().persistOverridesToCsv(targetFig, targetConfigDir != null && !targetHasCsvs);
    targetFig.setMode(Mode.PRODUCTION);

    String combinedNotes;
    if (customNotes == null || customNotes.isBlank()) {
      combinedNotes = autoDiffSummary.isEmpty() ? "Promoted snapshot" : "Tuned: " + autoDiffSummary;
    } else if (autoDiffSummary.isEmpty()) {
      combinedNotes = customNotes.trim();
    } else {
      combinedNotes = customNotes.trim() + " [" + autoDiffSummary + "]";
    }

    return targetFig.recordRelease("auto", author, combinedNotes, clock);
  }
}
