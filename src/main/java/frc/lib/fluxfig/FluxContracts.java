package frc.lib.fluxfig;

import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;

/**
 * Single source of truth for cross-repository file paths, JSON key names, and fail-closed contract
 * records shared across {@code FluxFig}, {@code FluxTray}, {@code FluxProcessor}, and robot code.
 */
public final class FluxContracts {

  public static final String ROBOT_STATE_HEARTBEAT_REMOTE_PATH = "/tmp/flux-robot-state";
  public static final String RUN_META_FILENAME = "run-meta.json";
  public static final String TRAY_RUN_META_FILENAME = "tray-run-meta.json";
  public static final String MANIFEST_FILENAME = "manifest.json";
  public static final String SYSTEM_SNAPSHOT_FILENAME = "system-snapshot.txt";
  public static final String TUNED_SNAPSHOT_REMOTE_PATH = "/tmp/fluxfig-tuned-snapshot.txt";
  public static final String DEPLOY_STAMP_FILENAME = "deploy-stamp.json";
  public static final String ROBOT_IDENTITY_FILENAME = "robot-identity.txt";

  /** Canonical fleet robot identity tokens shared across robot code, FluxTray, and FluxFig. */
  public static final List<String> KNOWN_ROBOT_IDS =
      List.of("COMP_2027", "PRACTICE_2027", "FUEL", "CORAL", "CHASSIS_3");

  private static final Set<String> KNOWN_ROBOT_ID_SET = Set.copyOf(KNOWN_ROBOT_IDS);

  public static final String CONFIG_SHA_KEY = "configSha";
  public static final String CONFIG_SHA256_KEY = "configSha256";
  public static final String LOG_CONFIG_SHA256_KEY = "ConfigSHA256";

  public static final String SOURCE_ROBOT = "robot";
  public static final String SOURCE_GUESSED = "guessed";

  private FluxContracts() {}

  /** Returns {@code true} if {@code raw} trims and uppercases to a canonical fleet robot ID. */
  public static boolean isKnownRobotId(String raw) {
    if (raw == null || raw.isBlank()) {
      return false;
    }
    return KNOWN_ROBOT_ID_SET.contains(raw.trim().toUpperCase(Locale.ROOT));
  }

  /**
   * Trims, uppercases, and validates {@code raw} against {@link #KNOWN_ROBOT_IDS}, throwing {@link
   * IllegalArgumentException} on blank, unknown, or misspelled tokens.
   */
  public static String normalizeRobotId(String raw) {
    if (raw == null || raw.isBlank()) {
      throw new IllegalArgumentException(
          "Robot ID must not be blank (expected one of "
              + String.join(", ", KNOWN_ROBOT_IDS)
              + ")");
    }
    String normalized = raw.trim().toUpperCase(Locale.ROOT);
    if (!KNOWN_ROBOT_ID_SET.contains(normalized)) {
      throw new IllegalArgumentException(
          "Unknown robot ID '"
              + raw.trim()
              + "' (expected one of "
              + String.join(", ", KNOWN_ROBOT_IDS)
              + ")");
    }
    return normalized;
  }

  /**
   * Robot-side lockout heartbeat written atomically to {@link #ROBOT_STATE_HEARTBEAT_REMOTE_PATH}.
   * Older producers that do not emit {@code MONO_MS} parse with {@code monoMs == -1L}.
   */
  public record RobotStateHeartbeat(
      String state,
      boolean enabled,
      boolean fmsAttached,
      long epochMs,
      long monoMs,
      String robotId) {

    public RobotStateHeartbeat {
      if (state == null || state.isBlank()) {
        throw new IllegalArgumentException("Heartbeat state must not be blank");
      }
      state = state.trim().toUpperCase(Locale.ROOT);
      if (!"DISABLED".equals(state) && !"ENABLED".equals(state) && !"FMS".equals(state)) {
        throw new IllegalArgumentException(
            "Invalid heartbeat state '" + state + "' (expected DISABLED, ENABLED, or FMS)");
      }
      if ("DISABLED".equals(state) && (enabled || fmsAttached)) {
        throw new IllegalArgumentException(
            "Inconsistent DISABLED heartbeat with enabled=" + enabled + ", fms=" + fmsAttached);
      }
      if ("ENABLED".equals(state) && (!enabled || fmsAttached)) {
        throw new IllegalArgumentException(
            "Inconsistent ENABLED heartbeat with enabled=" + enabled + ", fms=" + fmsAttached);
      }
      if ("FMS".equals(state) && !fmsAttached) {
        throw new IllegalArgumentException("Inconsistent FMS heartbeat with fmsAttached=false");
      }
      if (epochMs <= 0L) {
        throw new IllegalArgumentException("Heartbeat epochMs must be > 0 (got " + epochMs + ")");
      }
      if (monoMs < -1L) {
        throw new IllegalArgumentException(
            "Heartbeat monoMs must be -1 (absent) or >= 0 (got " + monoMs + ")");
      }
      if (robotId == null || robotId.isBlank()) {
        throw new IllegalArgumentException("Heartbeat robotId must not be blank");
      }
      robotId = robotId.trim();
    }

    /** Formats this heartbeat into the canonical key-value wire representation. */
    public String format() {
      return formatWithPid(-1L);
    }

    /** Formats this heartbeat, appending {@code PID=<pid>} when {@code pid > 0}. */
    public String formatWithPid(long pid) {
      StringBuilder sb = new StringBuilder(128);
      sb.append("STATE=").append(state).append('\n');
      sb.append("ENABLED=").append(enabled).append('\n');
      sb.append("FMS=").append(fmsAttached).append('\n');
      sb.append("EPOCH_MS=").append(epochMs).append('\n');
      if (monoMs >= 0L) {
        sb.append("MONO_MS=").append(monoMs).append('\n');
      }
      sb.append("ROBOT_ID=").append(robotId).append('\n');
      if (pid > 0L) {
        sb.append("PID=").append(pid).append('\n');
      }
      return sb.toString();
    }

    /** Returns true if this heartbeat is outside {@code +/- maxAgeMs} of {@code nowEpochMs}. */
    public boolean isStale(long nowEpochMs, long maxAgeMs) {
      if (nowEpochMs <= 0L || maxAgeMs < 0L) {
        return true;
      }
      return Math.abs(nowEpochMs - epochMs) > maxAgeMs;
    }

    /**
     * Strictly parses {@code /tmp/flux-robot-state} contents, throwing {@link
     * IllegalArgumentException} on any missing, corrupt, or contradictory required field.
     */
    public static RobotStateHeartbeat parse(String raw) {
      if (raw == null || raw.isBlank()) {
        throw new IllegalArgumentException("Heartbeat content must not be null or blank");
      }
      String state = null;
      Boolean enabled = null;
      Boolean fms = null;
      Long epochMs = null;
      long monoMs = -1L;
      String robotId = null;

      for (String rawLine : raw.split("\\R")) {
        String line = rawLine.trim();
        if (line.isEmpty()) {
          continue;
        }
        int eq = line.indexOf('=');
        if (eq <= 0) {
          throw new IllegalArgumentException(
              "Malformed heartbeat line (missing '='): '" + line + "'");
        }
        String key = line.substring(0, eq).trim();
        String value = line.substring(eq + 1).trim();
        switch (key) {
          case "STATE" -> state = value;
          case "ENABLED" -> enabled = parseStrictBool(key, value);
          case "FMS" -> fms = parseStrictBool(key, value);
          case "EPOCH_MS" -> epochMs = parseStrictLong(key, value);
          case "MONO_MS" -> {
            monoMs = parseStrictLong(key, value);
            if (monoMs < 0L) {
              throw new IllegalArgumentException(
                  "Heartbeat MONO_MS must be >= 0 (got " + monoMs + ")");
            }
          }
          case "ROBOT_ID" -> robotId = value;
          case "PID" -> {
            long pid = parseStrictLong(key, value);
            if (pid <= 0L) {
              throw new IllegalArgumentException("Heartbeat PID must be > 0 (got " + pid + ")");
            }
          }
          default -> {}
        }
      }

      if (state == null) {
        throw new IllegalArgumentException("Missing required heartbeat field: STATE");
      }
      if (enabled == null) {
        throw new IllegalArgumentException("Missing required heartbeat field: ENABLED");
      }
      if (fms == null) {
        throw new IllegalArgumentException("Missing required heartbeat field: FMS");
      }
      if (epochMs == null) {
        throw new IllegalArgumentException("Missing required heartbeat field: EPOCH_MS");
      }
      if (robotId == null || robotId.isBlank()) {
        throw new IllegalArgumentException("Missing required heartbeat field: ROBOT_ID");
      }
      return new RobotStateHeartbeat(state, enabled, fms, epochMs, monoMs, robotId);
    }
  }

  /**
   * Strict fail-closed {@code manifest.json} contract embedded in {@code .fluxpkg.zip} bundles.
   * Zero fields are silently defaulted on parse.
   */
  public record PackageManifest(
      String packageName,
      String targetPlatform,
      String channel,
      String gitSha,
      boolean gitDirty,
      String configSha,
      String authorLaptop) {

    public PackageManifest {
      packageName = requireNonBlank("packageName", packageName);
      targetPlatform = requireNonBlank("targetPlatform", targetPlatform);
      channel = requireChannel(channel);
      gitSha = requireNonBlank("gitSha", gitSha);
      configSha = requireNonBlank(CONFIG_SHA_KEY, configSha);
      authorLaptop = requireNonBlank("authorLaptop", authorLaptop);
    }

    /** Serializes this manifest to deterministic JSON using {@link FluxJson}. */
    public String toJson() {
      return "{\n"
          + "  \"packageName\": "
          + FluxJson.quote(packageName)
          + ",\n"
          + "  \"targetPlatform\": "
          + FluxJson.quote(targetPlatform)
          + ",\n"
          + "  \"channel\": "
          + FluxJson.quote(channel)
          + ",\n"
          + "  \"gitSha\": "
          + FluxJson.quote(gitSha)
          + ",\n"
          + "  \"gitDirty\": "
          + gitDirty
          + ",\n"
          + "  \""
          + CONFIG_SHA_KEY
          + "\": "
          + FluxJson.quote(configSha)
          + ",\n"
          + "  \"authorLaptop\": "
          + FluxJson.quote(authorLaptop)
          + "\n}\n";
    }

    /**
     * Strictly parses a {@code manifest.json} payload. Throws {@link IllegalArgumentException} if
     * any required field is missing, blank, or invalid.
     */
    public static PackageManifest fromJson(String json) {
      Map<String, String> obj = FluxJson.parseFlatObject(json);
      return new PackageManifest(
          FluxJson.requireString(obj, "packageName"),
          FluxJson.requireString(obj, "targetPlatform"),
          FluxJson.requireString(obj, "channel"),
          FluxJson.requireString(obj, "gitSha"),
          FluxJson.requireBoolean(obj, "gitDirty"),
          FluxJson.requireString(obj, CONFIG_SHA_KEY),
          FluxJson.requireString(obj, "authorLaptop"));
    }
  }

  /**
   * Typed {@code run-meta.json} / {@code tray-run-meta.json} contract with explicit provenance
   * source tags ({@link #SOURCE_ROBOT} vs. {@link #SOURCE_GUESSED}).
   */
  public record RunMeta(
      String robotId,
      String profile,
      String configSha256,
      String gitSha,
      String configChannel,
      String configPreset,
      int loopPeriodMs,
      String batteryId,
      String namedBattery,
      String watchVerdict,
      String source,
      String robotIdSource) {

    public RunMeta {
      robotId = requireNonBlank("robotId", robotId);
      profile = requireNonBlank("profile", profile);
      configSha256 = requireNonBlank(CONFIG_SHA256_KEY, configSha256);
      gitSha = requireNonBlank("gitSha", gitSha);
      configChannel = requireChannel(configChannel);
      configPreset = requireNonBlank("configPreset", configPreset);
      if (loopPeriodMs <= 0) {
        throw new IllegalArgumentException(
            "RunMeta loopPeriodMs must be > 0 (got " + loopPeriodMs + ")");
      }
      batteryId = batteryId == null ? "" : batteryId.trim();
      namedBattery = namedBattery == null ? "" : namedBattery.trim();
      watchVerdict = watchVerdict == null ? "" : watchVerdict.trim();
      source = requireSourceTag("source", source);
      robotIdSource = requireSourceTag("robotIdSource", robotIdSource);
    }

    /** Convenience constructor when {@code robotIdSource} matches {@code source}. */
    public RunMeta(
        String robotId,
        String profile,
        String configSha256,
        String gitSha,
        String configChannel,
        String configPreset,
        int loopPeriodMs,
        String batteryId,
        String namedBattery,
        String watchVerdict,
        String source) {
      this(
          robotId,
          profile,
          configSha256,
          gitSha,
          configChannel,
          configPreset,
          loopPeriodMs,
          batteryId,
          namedBattery,
          watchVerdict,
          source,
          source);
    }

    /** Serializes this run metadata record to deterministic JSON using {@link FluxJson}. */
    public String toJson() {
      return "{\n"
          + "  \"robotId\": "
          + FluxJson.quote(robotId)
          + ",\n"
          + "  \"profile\": "
          + FluxJson.quote(profile)
          + ",\n"
          + "  \""
          + CONFIG_SHA256_KEY
          + "\": "
          + FluxJson.quote(configSha256)
          + ",\n"
          + "  \"gitSha\": "
          + FluxJson.quote(gitSha)
          + ",\n"
          + "  \"configChannel\": "
          + FluxJson.quote(configChannel)
          + ",\n"
          + "  \"configPreset\": "
          + FluxJson.quote(configPreset)
          + ",\n"
          + "  \"loopPeriodMs\": "
          + loopPeriodMs
          + ",\n"
          + "  \"batteryId\": "
          + FluxJson.quote(batteryId)
          + ",\n"
          + "  \"namedBattery\": "
          + FluxJson.quote(namedBattery)
          + ",\n"
          + "  \"watchVerdict\": "
          + FluxJson.quote(watchVerdict)
          + ",\n"
          + "  \"source\": "
          + FluxJson.quote(source)
          + ",\n"
          + "  \"robotIdSource\": "
          + FluxJson.quote(robotIdSource)
          + "\n}\n";
    }

    /**
     * Strictly parses a {@code run-meta.json} or {@code tray-run-meta.json} payload. Throws {@link
     * IllegalArgumentException} on missing or corrupt required fields.
     */
    public static RunMeta fromJson(String json) {
      Map<String, String> obj = FluxJson.parseFlatObject(json);
      String robotId = FluxJson.requireString(obj, "robotId");
      String profile = FluxJson.requireString(obj, "profile");
      String configSha256 = FluxJson.requireString(obj, CONFIG_SHA256_KEY);
      String gitSha = FluxJson.requireString(obj, "gitSha");
      String configChannel = FluxJson.requireString(obj, "configChannel");
      String configPreset = FluxJson.requireString(obj, "configPreset");
      int loopPeriodMs = FluxJson.requireInt(obj, "loopPeriodMs");
      String batteryId = FluxJson.optionalString(obj, "batteryId", "");
      String namedBattery =
          FluxJson.optionalString(obj, "namedBattery")
              .or(() -> FluxJson.optionalString(obj, "batteryName"))
              .orElse("");
      String watchVerdict = FluxJson.optionalString(obj, "watchVerdict", "");
      String source = FluxJson.requireString(obj, "source");
      String robotIdSource =
          obj.containsKey("robotIdSource") ? FluxJson.requireString(obj, "robotIdSource") : source;
      return new RunMeta(
          robotId,
          profile,
          configSha256,
          gitSha,
          configChannel,
          configPreset,
          loopPeriodMs,
          batteryId,
          namedBattery,
          watchVerdict,
          source,
          robotIdSource);
    }
  }

  private static String requireNonBlank(String field, String value) {
    if (value == null || value.isBlank()) {
      throw new IllegalArgumentException("Required field '" + field + "' must not be blank");
    }
    return value.trim();
  }

  private static String requireChannel(String channel) {
    String clean = requireNonBlank("channel", channel).toUpperCase(Locale.ROOT);
    if (!"STABLE".equals(clean) && !"EXPERIMENTAL".equals(clean)) {
      throw new IllegalArgumentException(
          "Invalid channel '" + channel + "' (expected STABLE or EXPERIMENTAL)");
    }
    return clean;
  }

  private static String requireSourceTag(String field, String tag) {
    String clean = requireNonBlank(field, tag).toLowerCase(Locale.ROOT);
    if (!SOURCE_ROBOT.equals(clean) && !SOURCE_GUESSED.equals(clean)) {
      throw new IllegalArgumentException(
          "Invalid " + field + " '" + tag + "' (expected 'robot' or 'guessed')");
    }
    return clean;
  }

  private static boolean parseStrictBool(String key, String value) {
    if ("true".equalsIgnoreCase(value)) {
      return true;
    }
    if ("false".equalsIgnoreCase(value)) {
      return false;
    }
    throw new IllegalArgumentException(
        "Invalid boolean for heartbeat field " + key + ": '" + value + "'");
  }

  private static long parseStrictLong(String key, String value) {
    try {
      return Long.parseLong(value);
    } catch (NumberFormatException e) {
      throw new IllegalArgumentException(
          "Invalid integer for heartbeat field " + key + ": '" + value + "'", e);
    }
  }
}
