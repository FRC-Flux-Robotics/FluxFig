package frc.lib.fluxfig;

import frc.lib.fluxfig.FluxFig.ReleaseEntry;
import java.io.IOException;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.Map;

/**
 * CLI entry point for {@link FluxFig} standalone library ({@code java -jar fluxfig.jar ...}).
 * Validates commands and argument counts before touching {@code configDir}.
 */
public final class FluxFigMain {

  private static final String GENERAL_USAGE =
      "Usage: java -jar fluxfig.jar <validate|promote|release|sha256|get|tables|snapshot|pull>"
          + " <configDir_or_snapshot> [args...]";

  private FluxFigMain() {}

  public static void main(String[] args) {
    int exitCode = run(args, System.out, System.err);
    if (exitCode != 0) {
      System.exit(exitCode);
    }
  }

  /** Executes a CLI invocation and returns its exit code without calling {@link System#exit}. */
  public static int run(String[] args, PrintStream out, PrintStream err) {
    if (args == null || args.length < 1) {
      err.println(GENERAL_USAGE);
      return 1;
    }
    String cmd = args[0];

    switch (cmd) {
      case "pull" -> {
        err.println(
            "FluxFig SHEET PULL PARKED: Google Sheets sync is parked in src/parked/ and excluded"
                + " from fluxfig.jar; use Git-tracked deploy/configs/*.csv and 'validate'"
                + " instead.");
        return 2;
      }
      case "promote" -> {
        if (args.length < 3) {
          err.println(
              "Usage: java -jar fluxfig.jar promote <snapshotFile> <configDir> [author] [notes]");
          return 1;
        }
        return runPromote(args, out, err);
      }
      case "validate" -> {
        if (args.length < 2) {
          err.println("Usage: java -jar fluxfig.jar validate <configDir>");
          return 1;
        }
        return runValidate(Path.of(args[1]), out, err);
      }
      case "release" -> {
        if (args.length < 2) {
          err.println(
              "Usage: java -jar fluxfig.jar release <configDir> [version|auto] [author] [notes]");
          return 1;
        }
        return runRelease(args, out, err);
      }
      case "sha256" -> {
        if (args.length < 2) {
          err.println("Usage: java -jar fluxfig.jar sha256 <configDir>");
          return 1;
        }
        return runSha256(Path.of(args[1]), out, err);
      }
      case "get" -> {
        if (args.length < 4) {
          err.println("Usage: java -jar fluxfig.jar get <configDir> <profile> <key>");
          return 1;
        }
        return runGet(Path.of(args[1]), args[2], args[3], out, err);
      }
      case "tables" -> {
        if (args.length < 2) {
          err.println("Usage: java -jar fluxfig.jar tables <configDir>");
          return 1;
        }
        return runTables(Path.of(args[1]), out, err);
      }
      case "snapshot" -> {
        if (args.length < 2) {
          err.println("Usage: java -jar fluxfig.jar snapshot <configDir> [profile]");
          return 1;
        }
        String profile = args.length >= 3 ? args[2] : null;
        return runSnapshot(Path.of(args[1]), profile, out, err);
      }
      default -> {
        err.println("Unknown command: " + cmd);
        err.println(GENERAL_USAGE);
        return 1;
      }
    }
  }

  private static int runPromote(String[] args, PrintStream out, PrintStream err) {
    Path snapshotFile = Path.of(args[1]);
    Path targetConfigDir = Path.of(args[2]);
    String author = args.length >= 4 ? args[3] : "flux-team";
    String notes = args.length >= 5 ? args[4] : "";
    try {
      String snapshotText = Files.readString(snapshotFile, StandardCharsets.UTF_8);
      ReleaseEntry rel =
          FluxFig.promoteSnapshotToDirectory(snapshotText, targetConfigDir, author, notes);
      out.println(
          "FluxFig PROMOTE PASSED | Version="
              + rel.version()
              + " ("
              + rel.configSha256()
              + ") | Author="
              + rel.author()
              + " | Notes="
              + rel.notes());
      return 0;
    } catch (IOException | RuntimeException e) {
      err.println("FluxFig PROMOTE FAILED: " + e.getMessage());
      return 2;
    }
  }

  private static int runValidate(Path configDir, PrintStream out, PrintStream err) {
    try {
      FluxFig fig = FluxFig.load(configDir);
      List<String> errors = fig.validateStrict();
      if (!errors.isEmpty()) {
        err.println("FluxFig VALIDATION FAILED (" + errors.size() + " errors):");
        for (String error : errors) {
          err.println("  - " + error);
        }
        return 2;
      }
      out.println(
          "FluxFig VALIDATION PASSED | Version="
              + fig.getEffectiveVersion()
              + " | ConfigSHA256="
              + fig.getConfigSha256()
              + " | Tables="
              + fig.getTableNames()
              + " | Batteries="
              + fig.getBatteries().size());
      return 0;
    } catch (RuntimeException e) {
      err.println("FluxFig VALIDATION FAILED: " + e.getMessage());
      return 2;
    }
  }

  private static int runRelease(String[] args, PrintStream out, PrintStream err) {
    Path configDir = Path.of(args[1]);
    String version = args.length >= 3 ? args[2] : "auto";
    String author = args.length >= 4 ? args[3] : "flux-team";
    String notes = args.length >= 5 ? args[4] : "Published release";
    try {
      FluxFig fig = FluxFig.load(configDir);
      ReleaseEntry rel = fig.recordRelease(version, author, notes);
      out.println(
          "FluxFig RELEASE RECORDED | Version="
              + rel.version()
              + " ("
              + rel.configSha256()
              + ") | Author="
              + rel.author()
              + " | Notes="
              + rel.notes());
      return 0;
    } catch (IOException | RuntimeException e) {
      err.println("FluxFig RELEASE FAILED: " + e.getMessage());
      return 2;
    }
  }

  private static int runSha256(Path configDir, PrintStream out, PrintStream err) {
    try {
      FluxFig fig = FluxFig.load(configDir);
      out.println(fig.getConfigSha256());
      return 0;
    } catch (RuntimeException e) {
      err.println("FluxFig SHA256 FAILED: " + e.getMessage());
      return 2;
    }
  }

  private static int runGet(
      Path configDir, String profile, String key, PrintStream out, PrintStream err) {
    try {
      FluxFig fig = FluxFig.load(configDir);
      fig.setActiveProfile(profile);
      out.println(fig.getString(key));
      return 0;
    } catch (RuntimeException e) {
      err.println("FluxFig GET FAILED: " + e.getMessage());
      return 2;
    }
  }

  private static int runTables(Path configDir, PrintStream out, PrintStream err) {
    try {
      FluxFig fig = FluxFig.load(configDir);
      for (String table : fig.getTableNames()) {
        List<Map<String, String>> rows = fig.getTable(table);
        out.println(table + " (" + rows.size() + " rows)");
      }
      return 0;
    } catch (RuntimeException e) {
      err.println("FluxFig TABLES FAILED: " + e.getMessage());
      return 2;
    }
  }

  private static int runSnapshot(Path configDir, String profile, PrintStream out, PrintStream err) {
    try {
      FluxFig fig = FluxFig.load(configDir);
      if (profile != null) {
        fig.setActiveProfile(profile);
      }
      out.print(fig.getEffectiveSnapshot());
      return 0;
    } catch (RuntimeException e) {
      err.println("FluxFig SNAPSHOT FAILED: " + e.getMessage());
      return 2;
    }
  }
}
