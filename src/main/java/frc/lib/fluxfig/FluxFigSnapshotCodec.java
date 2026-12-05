package frc.lib.fluxfig;

import frc.lib.fluxfig.FluxFig.ActiveProfileDirective;
import frc.lib.fluxfig.FluxFig.Mode;
import frc.lib.fluxfig.FluxFig.OverrideKey;
import frc.lib.fluxfig.FluxFig.ReleaseEntry;
import frc.lib.fluxfig.FluxFig.TableCellOverrideKey;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * Package-private serializer and parser for {@code /FluxFig/EffectiveSnapshot}, {@code
 * /tmp/fluxfig-tuned-snapshot.txt}, {@code active-profile.txt} directives, diff summaries, and
 * {@code vN} release version tags.
 */
final class FluxFigSnapshotCodec {

  private static final Pattern TABLE_OVERRIDE_PIPE_PATTERN =
      Pattern.compile("^([^\\[]+)\\[([^|\\]]+)\\|([^\\]]+)\\]\\.([^:]+):\\s*(.*?)\\s*->\\s*(.*)$");

  private static final Pattern TABLE_OVERRIDE_COLON_PATTERN =
      Pattern.compile("^([^\\[]+)\\[(.+):([^:\\]]+)\\]\\.([^:]+):\\s*(.*?)\\s*->\\s*(.*)$");

  private FluxFigSnapshotCodec() {}

  static String formatTableOverrideKey(TableCellOverrideKey key) {
    String delimiter = key.rowKey().contains(":") ? "|" : ":";
    return key.tableName() + "[" + key.profile() + delimiter + key.rowKey() + "]." + key.column();
  }

  static String formatEffectiveSnapshot(
      FluxFig fig,
      Mode mode,
      String effectiveVersion,
      String configSha256,
      String activeProfile,
      Map<OverrideKey, String> runtimeOverrides,
      Map<TableCellOverrideKey, String> tableCellOverrides,
      Map<String, String> rawCsvFiles) {
    StringBuilder sb = new StringBuilder();
    sb.append("# FluxFig Effective Snapshot\n");
    sb.append("# Mode: ").append(mode.name()).append("\n");
    sb.append("# EffectiveVersion: ").append(effectiveVersion).append("\n");
    sb.append("# ConfigSHA256: ").append(configSha256).append("\n");
    sb.append("# ActiveProfile: ").append(activeProfile).append("\n");

    Map<String, String> paramDiffs = new LinkedHashMap<>();
    for (Map.Entry<OverrideKey, String> entry : runtimeOverrides.entrySet()) {
      String prof = entry.getKey().profile();
      String key = entry.getKey().key();
      String baseVal = fig.resolveFromCsvOnly(prof, key).orElse("<unset>");
      if (!baseVal.equals(entry.getValue())) {
        paramDiffs.put(prof + "." + key, baseVal + " -> " + entry.getValue());
      }
    }
    if (!paramDiffs.isEmpty()) {
      sb.append("# RuntimeOverrides:\n");
      for (Map.Entry<String, String> d : paramDiffs.entrySet()) {
        sb.append("#   ").append(d.getKey()).append(": ").append(d.getValue()).append("\n");
      }
    }

    Map<String, String> tableDiffs = new LinkedHashMap<>();
    for (Map.Entry<TableCellOverrideKey, String> entry : tableCellOverrides.entrySet()) {
      TableCellOverrideKey tk = entry.getKey();
      String baseVal =
          fig.resolveTableCellFromCsvOnly(tk.tableName(), tk.profile(), tk.rowKey(), tk.column())
              .orElse("<unset>");
      if (!baseVal.equals(entry.getValue())) {
        tableDiffs.put(formatTableOverrideKey(tk), baseVal + " -> " + entry.getValue());
      }
    }
    if (!tableDiffs.isEmpty()) {
      sb.append("# TableCellOverrides:\n");
      for (Map.Entry<String, String> d : tableDiffs.entrySet()) {
        sb.append("#   ").append(d.getKey()).append(": ").append(d.getValue()).append("\n");
      }
    }

    for (Map.Entry<String, String> fileEntry : rawCsvFiles.entrySet()) {
      sb.append("\n=== ").append(fileEntry.getKey()).append(" ===\n");
      sb.append(fileEntry.getValue().stripTrailing()).append("\n");
    }
    return sb.toString();
  }

  static FluxFig parseEffectiveSnapshot(String snapshotText) {
    if (snapshotText == null || snapshotText.isBlank()) {
      throw new IllegalArgumentException("Effective snapshot text must not be blank");
    }
    String normalized = FluxFigCsvCodec.normalizeLineEndings(snapshotText);
    List<String> lines = normalized.lines().toList();

    String parsedActiveProfile = "DEFAULT";
    Mode parsedMode = Mode.PRODUCTION;
    Map<OverrideKey, String> parsedOverrides = new LinkedHashMap<>();
    Map<TableCellOverrideKey, String> parsedTableOverrides = new LinkedHashMap<>();
    Map<String, StringBuilder> fileSections = new LinkedHashMap<>();

    String currentFile = null;
    int headerSection = 0;

    for (String line : lines) {
      String trimmed = line.trim();
      if (trimmed.startsWith("=== ") && trimmed.endsWith(" ===") && trimmed.length() > 8) {
        currentFile = trimmed.substring(4, trimmed.length() - 4).trim();
        if (currentFile.contains("/") || currentFile.contains("\\") || currentFile.contains("..")) {
          throw new IllegalArgumentException("Invalid snapshot section filename: " + currentFile);
        }
        headerSection = 0;
        fileSections.computeIfAbsent(currentFile, k -> new StringBuilder());
        continue;
      }
      if (currentFile == null) {
        if (trimmed.startsWith("# ActiveProfile:")) {
          parsedActiveProfile = trimmed.substring("# ActiveProfile:".length()).trim();
          headerSection = 0;
        } else if (trimmed.startsWith("# Mode:")) {
          String rawMode = trimmed.substring("# Mode:".length()).trim();
          if ("TUNING".equalsIgnoreCase(rawMode)) {
            parsedMode = Mode.TUNING;
          }
          headerSection = 0;
        } else if (trimmed.equals("# RuntimeOverrides:")) {
          headerSection = 1;
        } else if (trimmed.equals("# TableCellOverrides:")) {
          headerSection = 2;
        } else if (headerSection == 1 && trimmed.startsWith("#")) {
          parseRuntimeOverrideLine(trimmed.substring(1).trim(), parsedOverrides);
        } else if (headerSection == 2 && trimmed.startsWith("#")) {
          parseTableOverrideLine(trimmed.substring(1).trim(), parsedTableOverrides);
        }
      } else {
        fileSections.get(currentFile).append(line).append("\n");
      }
    }

    if (fileSections.isEmpty()) {
      throw new IllegalArgumentException(
          "No '=== <file>.csv ===' table sections found in effective snapshot");
    }

    Map<String, String> csvMap = new LinkedHashMap<>();
    for (Map.Entry<String, StringBuilder> e : fileSections.entrySet()) {
      csvMap.put(e.getKey(), e.getValue().toString());
    }
    FluxFig fig = FluxFig.fromCsvMap(csvMap, parsedActiveProfile);
    if (parsedMode == Mode.TUNING) {
      fig.setMode(Mode.TUNING);
    }
    for (Map.Entry<OverrideKey, String> ov : parsedOverrides.entrySet()) {
      fig.setOverrideUnchecked(ov.getKey().profile(), ov.getKey().key(), ov.getValue());
    }
    for (Map.Entry<TableCellOverrideKey, String> tov : parsedTableOverrides.entrySet()) {
      TableCellOverrideKey k = tov.getKey();
      fig.setTableCellOverrideUnchecked(
          k.tableName(), k.profile(), k.rowKey(), k.column(), tov.getValue());
    }
    return fig;
  }

  private static void parseRuntimeOverrideLine(
      String overrideLine, Map<OverrideKey, String> parsedOverrides) {
    int colonIdx = overrideLine.indexOf(": ");
    int arrowIdx = overrideLine.lastIndexOf(" -> ");
    if (colonIdx > 0 && arrowIdx > colonIdx) {
      String profAndKey = overrideLine.substring(0, colonIdx).trim();
      String newVal = overrideLine.substring(arrowIdx + 4).trim();
      int dotIdx = profAndKey.indexOf('.');
      if (dotIdx > 0) {
        String prof = profAndKey.substring(0, dotIdx).trim();
        String key = profAndKey.substring(dotIdx + 1).trim();
        parsedOverrides.put(
            new OverrideKey(FluxFigCsvCodec.normalizeProfileHeader(prof), key), newVal);
      }
    }
  }

  private static void parseTableOverrideLine(
      String overrideLine, Map<TableCellOverrideKey, String> parsedTableOverrides) {
    Matcher m = TABLE_OVERRIDE_PIPE_PATTERN.matcher(overrideLine);
    if (!m.matches()) {
      m = TABLE_OVERRIDE_COLON_PATTERN.matcher(overrideLine);
    }
    if (m.matches()) {
      String table = FluxFigCsvCodec.stripCsvExtension(m.group(1).trim()).toLowerCase(Locale.ROOT);
      String prof = FluxFigCsvCodec.normalizeProfileHeader(m.group(2).trim());
      String rowKey = m.group(3).trim();
      String col = m.group(4).trim();
      String newVal = m.group(6).trim();
      parsedTableOverrides.put(new TableCellOverrideKey(table, prof, rowKey, col), newVal);
    }
  }

  static String formatActiveProfileDirective(String profile, Mode mode, String configSha256) {
    String normProf = FluxFigCsvCodec.normalizeProfileHeader(profile == null ? "DEFAULT" : profile);
    Mode effMode = mode == null ? Mode.PRODUCTION : mode;
    String sha = configSha256 == null ? "" : configSha256.trim();
    return normProf + "\nmode=" + effMode.name() + "\nConfigSHA256=" + sha + "\n";
  }

  static String formatActiveProfileDirective(
      String profile, Mode mode, String configSha256, String channel, String preset) {
    String normProf = FluxFigCsvCodec.normalizeProfileHeader(profile == null ? "DEFAULT" : profile);
    Mode effMode = mode == null ? Mode.PRODUCTION : mode;
    String sha = configSha256 == null ? "" : configSha256.trim();
    String effChannel =
        (channel == null || channel.isBlank())
            ? (effMode == Mode.TUNING ? "EXPERIMENTAL" : "STABLE")
            : channel.trim().toUpperCase(Locale.ROOT);
    String effPreset =
        (preset == null || preset.isBlank())
            ? (effMode == Mode.TUNING ? "live-tuning" : "STABLE")
            : preset.trim();
    return normProf
        + "\nmode="
        + effMode.name()
        + "\nConfigSHA256="
        + sha
        + "\nchannel="
        + effChannel
        + "\npreset="
        + effPreset
        + "\n";
  }

  static ActiveProfileDirective parseActiveProfileDirective(String rawText) {
    if (rawText == null || rawText.isBlank()) {
      return new ActiveProfileDirective("DEFAULT", Mode.PRODUCTION, "", "STABLE", "STABLE");
    }
    String profile = "DEFAULT";
    Mode parsedMode = Mode.PRODUCTION;
    String sha = "";
    String channel = null;
    String preset = null;
    boolean profileSet = false;
    for (String rawLine : FluxFigCsvCodec.normalizeLineEndings(rawText).lines().toList()) {
      String line = rawLine.trim();
      if (line.isEmpty() || line.startsWith("#")) {
        continue;
      }
      int eq = line.indexOf('=');
      if (eq > 0) {
        String k = line.substring(0, eq).trim();
        String v = line.substring(eq + 1).trim();
        if ("profile".equalsIgnoreCase(k)) {
          profile = FluxFigCsvCodec.normalizeProfileHeader(v);
          profileSet = true;
        } else if ("mode".equalsIgnoreCase(k)) {
          parsedMode = "TUNING".equalsIgnoreCase(v) ? Mode.TUNING : Mode.PRODUCTION;
        } else if ("ConfigSHA256".equalsIgnoreCase(k)) {
          sha = v;
        } else if ("channel".equalsIgnoreCase(k)) {
          channel = v.toUpperCase(Locale.ROOT);
        } else if ("preset".equalsIgnoreCase(k)) {
          preset = v;
        }
      } else if (!profileSet) {
        profile = FluxFigCsvCodec.normalizeProfileHeader(line);
        profileSet = true;
      }
    }
    String effChannel =
        (channel == null || channel.isBlank())
            ? (parsedMode == Mode.TUNING ? "EXPERIMENTAL" : "STABLE")
            : channel;
    String effPreset =
        (preset == null || preset.isBlank())
            ? (parsedMode == Mode.TUNING ? "live-tuning" : "STABLE")
            : preset;
    return new ActiveProfileDirective(profile, parsedMode, sha, effChannel, effPreset);
  }

  static String computeNextReleaseVersionTag(List<ReleaseEntry> releases) {
    int maxV = 0;
    for (ReleaseEntry r : releases) {
      String v = r.version().trim();
      if ((v.startsWith("v") || v.startsWith("V")) && v.length() > 1) {
        try {
          int num = Integer.parseInt(v.substring(1));
          if (num > maxV) {
            maxV = num;
          }
        } catch (NumberFormatException ignored) {
        }
      }
    }
    return "v" + (maxV + 1);
  }

  static String formatDiffSummary(Map<String, String> diffs) {
    if (diffs.isEmpty()) {
      return "";
    }
    StringBuilder sb = new StringBuilder();
    int i = 0;
    for (Map.Entry<String, String> e : diffs.entrySet()) {
      if (i++ > 0) {
        sb.append("; ");
      }
      sb.append(e.getKey()).append(": ").append(e.getValue());
    }
    return sb.toString();
  }
}
