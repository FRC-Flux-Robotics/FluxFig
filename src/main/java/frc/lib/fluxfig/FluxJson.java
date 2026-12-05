package frc.lib.fluxfig;

import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;
import java.util.Optional;
import java.util.OptionalDouble;
import java.util.OptionalLong;

/**
 * Shared zero-dependency RFC-8259 JSON escaping, formatting, and flat-object parsing utilities
 * shared across {@code FluxFig}, {@code FluxTray}, {@code FluxProcessor}, and robot repositories.
 */
public final class FluxJson {

  private FluxJson() {}

  /** Escapes {@code s} for inclusion inside a JSON string literal (without outer quotes). */
  public static String escape(String s) {
    if (s == null || s.isEmpty()) {
      return "";
    }
    StringBuilder sb = new StringBuilder(s.length() + 8);
    for (int i = 0; i < s.length(); i++) {
      char ch = s.charAt(i);
      switch (ch) {
        case '"' -> sb.append("\\\"");
        case '\\' -> sb.append("\\\\");
        case '\b' -> sb.append("\\b");
        case '\f' -> sb.append("\\f");
        case '\n' -> sb.append("\\n");
        case '\r' -> sb.append("\\r");
        case '\t' -> sb.append("\\t");
        default -> {
          if (ch < 0x20) {
            sb.append(String.format(Locale.ROOT, "\\u%04x", (int) ch));
          } else {
            sb.append(ch);
          }
        }
      }
    }
    return sb.toString();
  }

  /** Formats {@code s} as a JSON string literal, or {@code "null"} if {@code s == null}. */
  public static String quote(String s) {
    if (s == null) {
      return "null";
    }
    return "\"" + escape(s) + "\"";
  }

  /**
   * Formats a double as an RFC-8259 JSON number using {@link Locale#ROOT}, returning {@code "null"}
   * for {@code NaN} or infinite values.
   */
  public static String formatDouble(double value) {
    if (!Double.isFinite(value)) {
      return "null";
    }
    if (value == 0.0) {
      return "0.0";
    }
    return Double.toString(value);
  }

  /**
   * Formats a double with fixed decimal precision using {@link Locale#ROOT}, returning {@code
   * "null"} for {@code NaN} or infinite values.
   */
  public static String formatDouble(double value, int decimalPlaces) {
    if (!Double.isFinite(value)) {
      return "null";
    }
    if (decimalPlaces < 0) {
      throw new IllegalArgumentException("decimalPlaces must be >= 0 (got " + decimalPlaces + ")");
    }
    double normalized = value == 0.0 ? 0.0 : value;
    return String.format(Locale.ROOT, "%." + decimalPlaces + "f", normalized);
  }

  /**
   * Parses a flat JSON object ({@code { "k": value, ... }}) into an insertion-ordered map of field
   * name to decoded string representation ({@code null} for JSON {@code null}). Strings are
   * properly tokenized and unescaped so embedded colons, commas, braces, and escaped quotes never
   * corrupt parsing. Nested arrays or objects are captured as balanced raw JSON slices.
   *
   * @throws IllegalArgumentException if {@code json} is null, blank, or syntactically invalid
   */
  public static Map<String, String> parseFlatObject(String json) {
    if (json == null || json.isBlank()) {
      throw new IllegalArgumentException("JSON object text must not be null or blank");
    }
    Cursor cursor = new Cursor(json);
    cursor.skipWhitespace();
    cursor.expect('{');
    cursor.skipWhitespace();

    Map<String, String> map = new LinkedHashMap<>();
    if (cursor.peek() == '}') {
      cursor.pos++;
      cursor.skipWhitespace();
      cursor.expectEnd();
      return Collections.unmodifiableMap(map);
    }

    while (true) {
      cursor.skipWhitespace();
      String key = cursor.readString();
      cursor.skipWhitespace();
      cursor.expect(':');
      cursor.skipWhitespace();
      String value = cursor.readValue();
      map.put(key, value);
      cursor.skipWhitespace();
      char next = cursor.peek();
      if (next == ',') {
        cursor.pos++;
      } else if (next == '}') {
        cursor.pos++;
        break;
      } else {
        throw new IllegalArgumentException(
            "Expected ',' or '}' at offset " + cursor.pos + " in JSON object");
      }
    }

    cursor.skipWhitespace();
    cursor.expectEnd();
    return Collections.unmodifiableMap(map);
  }

  /** Returns a required non-blank string field or throws {@link IllegalArgumentException}. */
  public static String requireString(Map<String, String> object, String key) {
    if (object == null || !object.containsKey(key)) {
      throw new IllegalArgumentException("Missing required JSON field '" + key + "'");
    }
    String value = object.get(key);
    if (value == null || value.isBlank()) {
      throw new IllegalArgumentException("Required JSON field '" + key + "' must not be blank");
    }
    return value;
  }

  /** Returns a required strict boolean field or throws {@link IllegalArgumentException}. */
  public static boolean requireBoolean(Map<String, String> object, String key) {
    String raw = requireString(object, key).trim();
    if ("true".equalsIgnoreCase(raw)) {
      return true;
    }
    if ("false".equalsIgnoreCase(raw)) {
      return false;
    }
    throw new IllegalArgumentException(
        "Invalid boolean value for JSON field '" + key + "': '" + raw + "'");
  }

  /** Returns a required integer field or throws {@link IllegalArgumentException}. */
  public static int requireInt(Map<String, String> object, String key) {
    String raw = requireString(object, key).trim();
    try {
      return Integer.parseInt(raw);
    } catch (NumberFormatException e) {
      throw new IllegalArgumentException(
          "Invalid integer value for JSON field '" + key + "': '" + raw + "'", e);
    }
  }

  /** Returns a required long field or throws {@link IllegalArgumentException}. */
  public static long requireLong(Map<String, String> object, String key) {
    String raw = requireString(object, key).trim();
    try {
      return Long.parseLong(raw);
    } catch (NumberFormatException e) {
      throw new IllegalArgumentException(
          "Invalid long value for JSON field '" + key + "': '" + raw + "'", e);
    }
  }

  /** Returns an optional non-blank string field. */
  public static Optional<String> optionalString(Map<String, String> object, String key) {
    if (object == null) {
      return Optional.empty();
    }
    String value = object.get(key);
    if (value == null || value.isBlank()) {
      return Optional.empty();
    }
    return Optional.of(value);
  }

  /** Returns an optional non-blank string field or {@code defaultValue} when absent/blank. */
  public static String optionalString(Map<String, String> object, String key, String defaultValue) {
    return optionalString(object, key).orElse(defaultValue);
  }

  /**
   * Returns an optional finite double field, or {@link OptionalDouble#empty()} when absent/null.
   *
   * @throws IllegalArgumentException if the field is present with a non-numeric or non-finite value
   */
  public static OptionalDouble optionalDouble(Map<String, String> object, String key) {
    if (object == null) {
      return OptionalDouble.empty();
    }
    String raw = object.get(key);
    if (raw == null || raw.isBlank()) {
      return OptionalDouble.empty();
    }
    try {
      double parsed = Double.parseDouble(raw.trim());
      if (!Double.isFinite(parsed)) {
        throw new IllegalArgumentException(
            "Non-finite double for JSON field '" + key + "': '" + raw + "'");
      }
      return OptionalDouble.of(parsed);
    } catch (NumberFormatException e) {
      throw new IllegalArgumentException(
          "Invalid double value for JSON field '" + key + "': '" + raw + "'", e);
    }
  }

  /** Returns an optional finite double field or {@code defaultValue} when absent/null. */
  public static double optionalDouble(Map<String, String> object, String key, double defaultValue) {
    return optionalDouble(object, key).orElse(defaultValue);
  }

  /**
   * Returns an optional long field, or {@link OptionalLong#empty()} when absent/null.
   *
   * @throws IllegalArgumentException if the field is present with an invalid integer value
   */
  public static OptionalLong optionalLong(Map<String, String> object, String key) {
    if (object == null) {
      return OptionalLong.empty();
    }
    String raw = object.get(key);
    if (raw == null || raw.isBlank()) {
      return OptionalLong.empty();
    }
    try {
      return OptionalLong.of(Long.parseLong(raw.trim()));
    } catch (NumberFormatException e) {
      throw new IllegalArgumentException(
          "Invalid long value for JSON field '" + key + "': '" + raw + "'", e);
    }
  }

  /** Returns an optional long field or {@code defaultValue} when absent/null. */
  public static long optionalLong(Map<String, String> object, String key, long defaultValue) {
    return optionalLong(object, key).orElse(defaultValue);
  }

  private static final class Cursor {
    private final String text;
    private final int length;
    private int pos;

    Cursor(String text) {
      this.text = text;
      this.length = text.length();
      this.pos = 0;
    }

    void skipWhitespace() {
      while (pos < length) {
        char ch = text.charAt(pos);
        if (ch == ' ' || ch == '\t' || ch == '\n' || ch == '\r') {
          pos++;
        } else {
          break;
        }
      }
    }

    char peek() {
      if (pos >= length) {
        throw new IllegalArgumentException("Unexpected end of JSON input at offset " + pos);
      }
      return text.charAt(pos);
    }

    void expect(char expected) {
      char actual = peek();
      if (actual != expected) {
        throw new IllegalArgumentException(
            "Expected '" + expected + "' at offset " + pos + " but found '" + actual + "'");
      }
      pos++;
    }

    void expectEnd() {
      if (pos < length) {
        throw new IllegalArgumentException(
            "Unexpected trailing JSON content at offset " + pos + ": '" + text.charAt(pos) + "'");
      }
    }

    String readString() {
      expect('"');
      StringBuilder sb = new StringBuilder();
      while (pos < length) {
        char ch = text.charAt(pos++);
        if (ch == '"') {
          return sb.toString();
        }
        if (ch < 0x20) {
          throw new IllegalArgumentException(
              "Unescaped control character in JSON string at offset " + (pos - 1));
        }
        if (ch == '\\') {
          if (pos >= length) {
            throw new IllegalArgumentException("Unterminated escape sequence in JSON string");
          }
          char esc = text.charAt(pos++);
          switch (esc) {
            case '"' -> sb.append('"');
            case '\\' -> sb.append('\\');
            case '/' -> sb.append('/');
            case 'b' -> sb.append('\b');
            case 'f' -> sb.append('\f');
            case 'n' -> sb.append('\n');
            case 'r' -> sb.append('\r');
            case 't' -> sb.append('\t');
            case 'u' -> {
              if (pos + 4 > length) {
                throw new IllegalArgumentException("Truncated \\u escape at offset " + (pos - 2));
              }
              String hex = text.substring(pos, pos + 4);
              try {
                sb.append((char) Integer.parseInt(hex, 16));
              } catch (NumberFormatException e) {
                throw new IllegalArgumentException(
                    "Invalid \\u escape '\\u" + hex + "' at offset " + (pos - 2), e);
              }
              pos += 4;
            }
            default ->
                throw new IllegalArgumentException(
                    "Invalid JSON escape '\\" + esc + "' at offset " + (pos - 2));
          }
        } else {
          sb.append(ch);
        }
      }
      throw new IllegalArgumentException("Unterminated JSON string literal");
    }

    String readValue() {
      char ch = peek();
      if (ch == '"') {
        return readString();
      }
      if (ch == '{' || ch == '[') {
        return readBalancedContainer();
      }
      if (ch == 't') {
        expectLiteral("true");
        return "true";
      }
      if (ch == 'f') {
        expectLiteral("false");
        return "false";
      }
      if (ch == 'n') {
        expectLiteral("null");
        return null;
      }
      if (ch == '-' || (ch >= '0' && ch <= '9')) {
        return readNumber();
      }
      throw new IllegalArgumentException(
          "Unexpected JSON value token '" + ch + "' at offset " + pos);
    }

    private void expectLiteral(String literal) {
      if (pos + literal.length() > length
          || !text.regionMatches(pos, literal, 0, literal.length())) {
        throw new IllegalArgumentException(
            "Expected JSON literal '" + literal + "' at offset " + pos);
      }
      pos += literal.length();
    }

    private String readNumber() {
      int start = pos;
      if (pos < length && text.charAt(pos) == '-') {
        pos++;
      }
      if (pos >= length) {
        throw new IllegalArgumentException("Invalid JSON number at offset " + start);
      }
      char first = text.charAt(pos);
      if (first == '0') {
        pos++;
      } else if (first >= '1' && first <= '9') {
        while (pos < length && Character.isDigit(text.charAt(pos))) {
          pos++;
        }
      } else {
        throw new IllegalArgumentException("Invalid JSON number at offset " + start);
      }
      if (pos < length && text.charAt(pos) == '.') {
        pos++;
        int fracStart = pos;
        while (pos < length && Character.isDigit(text.charAt(pos))) {
          pos++;
        }
        if (pos == fracStart) {
          throw new IllegalArgumentException("Invalid JSON fractional number at offset " + start);
        }
      }
      if (pos < length && (text.charAt(pos) == 'e' || text.charAt(pos) == 'E')) {
        pos++;
        if (pos < length && (text.charAt(pos) == '+' || text.charAt(pos) == '-')) {
          pos++;
        }
        int expStart = pos;
        while (pos < length && Character.isDigit(text.charAt(pos))) {
          pos++;
        }
        if (pos == expStart) {
          throw new IllegalArgumentException("Invalid JSON exponent at offset " + start);
        }
      }
      return text.substring(start, pos);
    }

    private String readBalancedContainer() {
      int start = pos;
      int depth = 0;
      boolean inString = false;
      while (pos < length) {
        char ch = text.charAt(pos++);
        if (inString) {
          if (ch == '\\') {
            if (pos >= length) {
              throw new IllegalArgumentException("Unterminated escape inside nested JSON value");
            }
            pos++;
          } else if (ch == '"') {
            inString = false;
          }
          continue;
        }
        if (ch == '"') {
          inString = true;
        } else if (ch == '{' || ch == '[') {
          depth++;
        } else if (ch == '}' || ch == ']') {
          depth--;
          if (depth == 0) {
            return text.substring(start, pos);
          }
        }
      }
      throw new IllegalArgumentException("Unterminated nested JSON container at offset " + start);
    }
  }
}
