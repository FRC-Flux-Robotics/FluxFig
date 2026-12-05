package frc.lib.fluxfig;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.AtomicMoveNotSupportedException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.security.MessageDigest;
import java.security.NoSuchAlgorithmException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Comparator;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;

/**
 * Package-private RFC-4180 CSV parser (supporting multiline quoted fields and preserved quoted
 * whitespace), behavioral preset merger, identifier normalizer, atomic file writer, and
 * deterministic {@code ConfigSHA256} digest calculator.
 */
final class FluxFigCsvCodec {

  private FluxFigCsvCodec() {}

  static String normalizeLineEndings(String text) {
    if (text == null) {
      return "";
    }
    String withoutBom = text.startsWith("\uFEFF") ? text.substring(1) : text;
    return withoutBom.replace("\r\n", "\n").replace("\r", "\n").stripTrailing() + "\n";
  }

  static String normalizeIdentifier(String s) {
    if (s == null) {
      return "";
    }
    return s.replace("\uFEFF", "")
        .replace("@", "")
        .replace("_", "")
        .replace("-", "")
        .replace(" ", "")
        .trim()
        .toLowerCase(Locale.ROOT);
  }

  static String normalizeProfileHeader(String s) {
    if (s == null) {
      return "";
    }
    String t = s.replace("\uFEFF", "").trim();
    return t.startsWith("@") ? t.substring(1).trim() : t;
  }

  static String stripCsvExtension(String name) {
    String t = name.trim();
    if (t.toLowerCase(Locale.ROOT).endsWith(".csv")) {
      return t.substring(0, t.length() - 4);
    }
    return t;
  }

  /**
   * RFC-4180 CSV record parser handling multiline quoted cells, escaped quotes ({@code ""}),
   * comment lines ({@code #}) outside quotes, and preserving intentional whitespace inside quoted
   * fields while trimming unquoted fields.
   */
  static List<String[]> parseCsvRecords(String rawContent) {
    if (rawContent == null || rawContent.isEmpty()) {
      return Collections.emptyList();
    }
    String text = rawContent.startsWith("\uFEFF") ? rawContent.substring(1) : rawContent;
    text = text.replace("\r\n", "\n").replace("\r", "\n");

    List<String[]> records = new ArrayList<>();
    List<String> currentRecord = new ArrayList<>();
    StringBuilder field = new StringBuilder();
    boolean inQuotes = false;
    boolean fieldWasQuoted = false;
    boolean fieldClosedQuote = false;

    int i = 0;
    int len = text.length();
    while (i < len) {
      if (!inQuotes && currentRecord.isEmpty() && field.length() == 0 && !fieldWasQuoted) {
        int lineEnd = text.indexOf('\n', i);
        int end = lineEnd < 0 ? len : lineEnd;
        int firstNonWs = i;
        while (firstNonWs < end
            && (text.charAt(firstNonWs) == ' ' || text.charAt(firstNonWs) == '\t')) {
          firstNonWs++;
        }
        if (firstNonWs == end || text.charAt(firstNonWs) == '#') {
          i = lineEnd < 0 ? len : lineEnd + 1;
          continue;
        }
      }

      char ch = text.charAt(i++);
      if (inQuotes) {
        if (ch == '"') {
          if (i < len && text.charAt(i) == '"') {
            field.append('"');
            i++;
          } else {
            inQuotes = false;
            fieldClosedQuote = true;
          }
        } else {
          field.append(ch);
        }
      } else {
        if (ch == '"' && !fieldWasQuoted && isAllHorizontalSpace(field)) {
          field.setLength(0);
          inQuotes = true;
          fieldWasQuoted = true;
          fieldClosedQuote = false;
        } else if (ch == ',') {
          currentRecord.add(fieldWasQuoted ? field.toString() : field.toString().trim());
          field.setLength(0);
          fieldWasQuoted = false;
          fieldClosedQuote = false;
        } else if (ch == '\n') {
          currentRecord.add(fieldWasQuoted ? field.toString() : field.toString().trim());
          records.add(currentRecord.toArray(new String[0]));
          currentRecord.clear();
          field.setLength(0);
          fieldWasQuoted = false;
          fieldClosedQuote = false;
        } else if (fieldClosedQuote && (ch == ' ' || ch == '\t')) {
          // Ignore trailing unquoted horizontal whitespace immediately following a closing quote.
        } else {
          field.append(ch);
        }
      }
    }

    if (!currentRecord.isEmpty() || field.length() > 0 || fieldWasQuoted) {
      currentRecord.add(fieldWasQuoted ? field.toString() : field.toString().trim());
      records.add(currentRecord.toArray(new String[0]));
    }
    return records;
  }

  private static boolean isAllHorizontalSpace(StringBuilder sb) {
    for (int i = 0; i < sb.length(); i++) {
      char c = sb.charAt(i);
      if (c != ' ' && c != '\t') {
        return false;
      }
    }
    return true;
  }

  /** RFC-4180 compatible single-record CSV parser preserving quoted whitespace. */
  static String[] parseCsvLine(String line) {
    List<String[]> parsed = parseCsvRecords(line);
    return parsed.isEmpty() ? new String[0] : parsed.get(0);
  }

  static String formatCsvCell(String value) {
    if (value == null) {
      return "";
    }
    boolean hasEdgeWhitespace =
        !value.isEmpty()
            && (Character.isWhitespace(value.charAt(0))
                || Character.isWhitespace(value.charAt(value.length() - 1)));
    if (value.contains(",")
        || value.contains("\"")
        || value.contains("\n")
        || value.contains("\r")
        || hasEdgeWhitespace) {
      return "\"" + value.replace("\"", "\"\"") + "\"";
    }
    return value;
  }

  static List<String> extractLeadingCommentLines(String rawCsv) {
    if (rawCsv == null || rawCsv.isBlank()) {
      return List.of();
    }
    List<String> comments = new ArrayList<>();
    for (String line : normalizeLineEndings(rawCsv).lines().toList()) {
      String trimmed = line.trim();
      if (trimmed.isEmpty()) {
        continue;
      }
      if (trimmed.startsWith("#")) {
        comments.add(trimmed);
      } else {
        break;
      }
    }
    return comments;
  }

  static List<String> extractHeaderColumns(String rawCsv, List<String> defaultHeaders) {
    if (rawCsv != null && !rawCsv.isBlank()) {
      List<String[]> records = parseCsvRecords(rawCsv);
      if (!records.isEmpty() && records.get(0).length > 0) {
        return new ArrayList<>(Arrays.asList(records.get(0)));
      }
    }
    return new ArrayList<>(defaultHeaders);
  }

  static boolean containsNormalizedHeader(List<String> headers, String targetCol) {
    String norm = normalizeIdentifier(targetCol);
    for (String h : headers) {
      if (normalizeIdentifier(h).equals(norm)) {
        return true;
      }
    }
    return false;
  }

  static void ensureHeaderPresent(List<String> headers, String colName) {
    if (!containsNormalizedHeader(headers, colName)) {
      headers.add(colName);
    }
  }

  static String findCellByColumnName(Map<String, String> row, String componentName) {
    if (row.containsKey(componentName)) {
      return row.get(componentName);
    }
    String normTarget = normalizeIdentifier(componentName);
    for (Map.Entry<String, String> entry : row.entrySet()) {
      if (normalizeIdentifier(entry.getKey()).equals(normTarget)) {
        return entry.getValue();
      }
    }
    return null;
  }

  static String findCellByColumnNameOrDefault(
      Map<String, String> row, String componentName, String defaultValue) {
    String v = findCellByColumnName(row, componentName);
    return v != null ? v : defaultValue;
  }

  static void putCellPreservingHeaderCase(
      Map<String, String> row, List<String> headers, String colName, String value) {
    String norm = normalizeIdentifier(colName);
    for (String existingKey : row.keySet()) {
      if (normalizeIdentifier(existingKey).equals(norm)) {
        row.put(existingKey, value);
        return;
      }
    }
    for (String h : headers) {
      if (normalizeIdentifier(h).equals(norm)) {
        row.put(h, value);
        return;
      }
    }
    row.put(colName, value);
  }

  static void writeCsvFileAtomically(Path dir, String fileName, String content) throws IOException {
    if (fileName == null
        || fileName.isBlank()
        || fileName.contains("/")
        || fileName.contains("\\")
        || fileName.contains("..")) {
      throw new IllegalArgumentException("Refusing invalid CSV file name: " + fileName);
    }
    Path normDir = dir.toAbsolutePath().normalize();
    Path targetPath = normDir.resolve(fileName).normalize();
    if (!targetPath.startsWith(normDir)) {
      throw new IllegalArgumentException("CSV file path escapes config directory: " + fileName);
    }
    writeFileAtomically(targetPath, normalizeLineEndings(content));
  }

  static void writeFileAtomically(Path targetPath, String content) throws IOException {
    Path parent = targetPath.toAbsolutePath().normalize().getParent();
    if (parent != null) {
      Files.createDirectories(parent);
    }
    Path tmpPath =
        parent != null
            ? Files.createTempFile(parent, "." + targetPath.getFileName() + ".", ".tmp")
            : Files.createTempFile("." + targetPath.getFileName() + ".", ".tmp");
    try {
      Files.writeString(tmpPath, content, StandardCharsets.UTF_8);
      try {
        Files.move(
            tmpPath,
            targetPath,
            StandardCopyOption.ATOMIC_MOVE,
            StandardCopyOption.REPLACE_EXISTING);
      } catch (AtomicMoveNotSupportedException e) {
        Files.move(tmpPath, targetPath, StandardCopyOption.REPLACE_EXISTING);
      }
    } catch (IOException | RuntimeException e) {
      try {
        Files.deleteIfExists(tmpPath);
      } catch (IOException ignored) {
      }
      throw e;
    }
  }

  static String computeConfigSha256(Map<String, String> normalizedFiles) {
    try {
      MessageDigest md = MessageDigest.getInstance("SHA-256");
      List<String> sortedFileNames = new ArrayList<>(normalizedFiles.keySet());
      sortedFileNames.sort(Comparator.naturalOrder());
      for (String fileName : sortedFileNames) {
        String tableName = stripCsvExtension(fileName);
        if (!"releases".equalsIgnoreCase(tableName)) {
          md.update((fileName + "\n").getBytes(StandardCharsets.UTF_8));
          md.update(normalizedFiles.get(fileName).getBytes(StandardCharsets.UTF_8));
        }
      }
      byte[] digest = md.digest();
      StringBuilder hex = new StringBuilder();
      for (int i = 0; i < 4; i++) {
        hex.append(String.format("%02x", digest[i]));
      }
      return hex.toString();
    } catch (NoSuchAlgorithmException e) {
      throw new IllegalStateException("SHA-256 unavailable", e);
    }
  }

  /**
   * Merges a behavioral delta preset CSV ({@code key,DEFAULT} or {@code key,value}) onto {@code
   * baseParametersCsv}. Strictly rejects structural/hardware keys and any preset key not present in
   * {@code baseParametersCsv}.
   */
  static String mergeBehavioralPresetParametersCsv(
      String baseParametersCsv, String presetCsv, String targetRobotProfile) {
    if (baseParametersCsv == null || baseParametersCsv.isBlank()) {
      throw new IllegalArgumentException("Base parameters.csv must not be blank");
    }
    if (presetCsv == null || presetCsv.isBlank()) {
      throw new IllegalArgumentException("Behavioral preset CSV must not be blank");
    }
    String normTargetRobot =
        (targetRobotProfile == null || targetRobotProfile.isBlank())
            ? ""
            : normalizeProfileHeader(targetRobotProfile);

    Map<String, String> presetValues = parseBehavioralPresetDeltas(presetCsv, normTargetRobot);
    if (presetValues.isEmpty()) {
      throw new IllegalArgumentException("Behavioral preset CSV contains zero parameter overrides");
    }

    String normalizedBase = normalizeLineEndings(baseParametersCsv);
    List<String> leadingComments = extractLeadingCommentLines(normalizedBase);
    List<String> rawHeaders = extractHeaderColumns(normalizedBase, List.of("key", "DEFAULT"));
    String keyHeader = rawHeaders.isEmpty() ? "key" : rawHeaders.get(0);
    List<String> profileHeaders = new ArrayList<>();
    List<String> normProfiles = new ArrayList<>();
    for (int i = 1; i < rawHeaders.size(); i++) {
      profileHeaders.add(rawHeaders.get(i));
      normProfiles.add(normalizeProfileHeader(rawHeaders.get(i)));
    }
    if (!normProfiles.contains("DEFAULT")) {
      profileHeaders.add(0, "DEFAULT");
      normProfiles.add(0, "DEFAULT");
    }

    Map<String, List<String>> paramHeaders = new LinkedHashMap<>();
    Map<String, String> canonicalKeys = new LinkedHashMap<>();
    Map<String, String> keySources = new LinkedHashMap<>();
    Map<String, Map<String, String>> baseTable = new LinkedHashMap<>();
    Map<String, List<Map<String, String>>> ignoredRelational = new LinkedHashMap<>();
    List<String> parseErrors = new ArrayList<>();
    parseAndClassifyCsv(
        "parameters",
        normalizedBase,
        paramHeaders,
        canonicalKeys,
        keySources,
        baseTable,
        ignoredRelational,
        parseErrors);
    if (!parseErrors.isEmpty()) {
      throw new IllegalArgumentException("Malformed base parameters.csv: " + parseErrors);
    }

    Map<String, Map<String, String>> mergedRows = new LinkedHashMap<>();
    for (Map.Entry<String, Map<String, String>> entry : baseTable.entrySet()) {
      mergedRows.put(entry.getKey(), new LinkedHashMap<>(entry.getValue()));
    }

    for (Map.Entry<String, String> delta : presetValues.entrySet()) {
      String rawKey = delta.getKey();
      String normKey = normalizeIdentifier(rawKey);
      if (FluxFig.isStructuralParameterKey(rawKey)) {
        throw new IllegalArgumentException(
            "Behavioral preset cannot modify structural/hardware parameter: " + rawKey);
      }
      if (!canonicalKeys.containsKey(normKey)) {
        throw new IllegalArgumentException(
            "Behavioral preset references unknown parameter key not present in base parameters.csv:"
                + " "
                + rawKey);
      }
      String canonicalKey = canonicalKeys.get(normKey);
      Map<String, String> cells = mergedRows.get(canonicalKey);
      cells.put("DEFAULT", delta.getValue());
      if (!normTargetRobot.isEmpty() && !"DEFAULT".equalsIgnoreCase(normTargetRobot)) {
        cells.remove(normTargetRobot);
      }
    }

    StringBuilder sb = new StringBuilder();
    for (String cmt : leadingComments) {
      sb.append(cmt).append('\n');
    }
    sb.append(formatCsvCell(keyHeader));
    for (String ph : profileHeaders) {
      sb.append(',').append(formatCsvCell(ph));
    }
    sb.append('\n');
    for (Map.Entry<String, Map<String, String>> rowEntry : mergedRows.entrySet()) {
      sb.append(formatCsvCell(rowEntry.getKey()));
      Map<String, String> cells = rowEntry.getValue();
      for (String np : normProfiles) {
        sb.append(',').append(formatCsvCell(cells.getOrDefault(np, "")));
      }
      sb.append('\n');
    }
    return normalizeLineEndings(sb.toString());
  }

  private static Map<String, String> parseBehavioralPresetDeltas(
      String presetCsv, String normTargetRobot) {
    List<String[]> records = parseCsvRecords(presetCsv);
    if (records.isEmpty() || records.get(0).length < 2) {
      throw new IllegalArgumentException(
          "Behavioral preset CSV must have header 'key,DEFAULT' or 'key,value'");
    }
    String[] headers = records.get(0);
    String firstCol = normalizeProfileHeader(headers[0]);
    if (!"key".equalsIgnoreCase(firstCol)) {
      throw new IllegalArgumentException(
          "Behavioral preset CSV first column must be 'key' (got '" + headers[0] + "')");
    }

    int defaultColIdx = -1;
    int targetRobotColIdx = -1;
    for (int c = 1; c < headers.length; c++) {
      String col = normalizeProfileHeader(headers[c]);
      if ("DEFAULT".equalsIgnoreCase(col) || "value".equalsIgnoreCase(col)) {
        if (defaultColIdx < 0) {
          defaultColIdx = c;
        }
      }
      if (!normTargetRobot.isEmpty() && col.equalsIgnoreCase(normTargetRobot)) {
        targetRobotColIdx = c;
      }
    }
    if (defaultColIdx < 0) {
      defaultColIdx = 1;
    }

    Map<String, String> deltas = new LinkedHashMap<>();
    for (int r = 1; r < records.size(); r++) {
      String[] cols = records.get(r);
      if (cols.length == 0 || cols[0].isBlank()) {
        continue;
      }
      String key = cols[0].trim();
      if (FluxFig.isStructuralParameterKey(key)) {
        throw new IllegalArgumentException(
            "Behavioral preset cannot modify structural/hardware parameter: " + key);
      }
      String val = "";
      if (targetRobotColIdx >= 0
          && targetRobotColIdx < cols.length
          && !cols[targetRobotColIdx].isBlank()) {
        val = cols[targetRobotColIdx].trim();
      } else if (defaultColIdx < cols.length && !cols[defaultColIdx].isBlank()) {
        val = cols[defaultColIdx].trim();
      }
      if (!val.isEmpty()) {
        deltas.put(key, val);
      }
    }
    return deltas;
  }

  static void parseAndClassifyCsv(
      String tableName,
      String content,
      Map<String, List<String>> parameterHeaders,
      Map<String, String> parameterCanonicalKeys,
      Map<String, String> parameterKeySourceFile,
      Map<String, Map<String, String>> parameterTable,
      Map<String, List<Map<String, String>>> relationalTables,
      List<String> csvParseErrors) {
    List<String[]> records = parseCsvRecords(content);
    if (records.isEmpty() || records.get(0).length == 0) {
      return;
    }
    String[] headers = records.get(0);
    String firstHeader = normalizeProfileHeader(headers[0]);
    if ("key".equalsIgnoreCase(firstHeader)) {
      List<String> normHeaders = new ArrayList<>();
      for (int c = 1; c < headers.length; c++) {
        normHeaders.add(normalizeProfileHeader(headers[c]));
      }
      parameterHeaders.put(tableName.toLowerCase(Locale.ROOT), normHeaders);

      Set<String> seenNormKeysInFile = new LinkedHashSet<>();
      int dataRowNum = 0;
      for (int r = 1; r < records.size(); r++) {
        String[] cols = records.get(r);
        dataRowNum++;
        if (cols.length == 0 || cols[0].isEmpty()) {
          continue;
        }
        String key = cols[0];
        String normKey = normalizeIdentifier(key);
        if (!seenNormKeysInFile.add(normKey)) {
          csvParseErrors.add(
              tableName
                  + ".csv [row "
                  + dataRowNum
                  + ", col 'key']: duplicate parameter key '"
                  + key
                  + "'");
        } else if (parameterCanonicalKeys.containsKey(normKey)
            && !parameterKeySourceFile
                .get(parameterCanonicalKeys.get(normKey))
                .equalsIgnoreCase(tableName + ".csv")) {
          String existingKey = parameterCanonicalKeys.get(normKey);
          csvParseErrors.add(
              tableName
                  + ".csv [row "
                  + dataRowNum
                  + ", col 'key']: duplicate parameter key '"
                  + key
                  + "' already defined in "
                  + parameterKeySourceFile.get(existingKey));
        } else {
          parameterCanonicalKeys.put(normKey, key);
          parameterKeySourceFile.put(key, tableName + ".csv");
        }
        String canonicalKey = parameterCanonicalKeys.getOrDefault(normKey, key);
        Map<String, String> rowMap =
            parameterTable.computeIfAbsent(canonicalKey, k -> new LinkedHashMap<>());
        for (int c = 1; c < headers.length && c < cols.length; c++) {
          String val = cols[c];
          if (!val.isEmpty()) {
            rowMap.put(normalizeProfileHeader(headers[c]), val);
          }
        }
      }
    } else {
      List<Map<String, String>> rows = new ArrayList<>();
      for (int r = 1; r < records.size(); r++) {
        String[] cols = records.get(r);
        Map<String, String> row = new LinkedHashMap<>();
        for (int c = 0; c < headers.length; c++) {
          String cell = c < cols.length ? cols[c] : "";
          row.put(headers[c], cell);
        }
        rows.add(Collections.unmodifiableMap(row));
      }
      relationalTables.put(tableName.toLowerCase(Locale.ROOT), Collections.unmodifiableList(rows));
    }
  }
}
