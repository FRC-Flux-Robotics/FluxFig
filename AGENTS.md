# AGENTS.md — FluxFig Repository Guide (FRC Team 10413)

## 1. Repository Overview & Scope
`FluxFig` (`frc.lib.fluxfig`) is the **standalone pure-Java 17 configuration engine, shared cross-repo contracts & JSON utilities, binary `.wpilog` codec, and 14-metric `system-snapshot.txt` evaluator** (`--release 17`, zero WPILib or external Maven dependencies) for **FRC Team 10413 (FLUX Robotics)**:
- [`README.md`](README.md): Full API, CLI usage, CSV schemas, validator bounds, and two-mode (`PRODUCTION` vs. `TUNING`) workflow.
- [`src/main/java/frc/lib/fluxfig/`](src/main/java/frc/lib/fluxfig/) (all files strictly `<= 800` lines):
  - `FluxFig.java`: Public facade, canonical structural key sets (`STRUCTURAL_PARAMETER_KEYS`, `STRUCTURAL_MECHANISM_COLUMNS`, `STRUCTURAL_SWERVE_COLUMNS`), typed spec records (`MechanismSpec` with optional `moiKgM2`, `CameraSpec`, `BatterySpec`, `AprilTagSpec`, `ReleaseEntry`), and profile inheritance (`<Profile>:<Overlay> -> <Profile> -> DEFAULT`).
  - `FluxFigStore.java` & `FluxFigQueries.java`: Disk loading, fail-closed validated reload (`expectedConfigSha256` + `validateStrict()` before live-map swap), CSV persistence, release tracking, `promoteSnapshotToDirectory(..., Clock)`, and typed profile-hierarchy queries.
  - `FluxFigTuning.java`: Live `Mode.TUNING` topic publishing, structural guards, dashboard input validation, FMS production lock, and atomic RAM-disk snapshot writes.
  - `FluxFigCsvCodec.java` & `FluxFigTableSerializer.java`: RFC-4180 multiline quoted CSV parser, deterministic cross-OS `ConfigSHA256`, strict behavioral preset merger, and `#`-comment-preserving CSV serializers.
  - `FluxFigSnapshotCodec.java`: `.wpilog` effective snapshot serializer/parser (supporting overlay profiles containing colons), `active-profile.txt` directive codec, and release tag helpers.
  - `FluxFigRecordBinder.java`: Reflective Java `record` binder (`@DefaultValue`, `@RowKey`, `@Tunable`), profile-isolated cell override resolution, `@RowKey` lookup, and finite-guarded linear interpolation.
  - `FluxFigValidator.java`, `FluxFigParameterValidator.java`, `FluxFigMechanismValidator.java`, `FluxFigTableValidator.java`: Strict hardware safety validators (`60 A` stator/slip, `40 A` supply, speed/dimension bounds, exact integer `loopPeriodMs`, roboRIO `auxCanBus=rio`, SystemCore odd CAN FD blocking `can_s1`/`can_s3`, cross-profile CAN ID collision checks, `apriltags.csv` layout validation).
  - `FluxContracts.java`: Shared cross-repo filenames, keys, and fail-closed `RobotStateHeartbeat`, `PackageManifest`, and `RunMeta` records.
  - `FluxJson.java`: Shared RFC-8259 JSON escaping, finite double formatting, and flat-object tokenizer with typed getters.
  - `FluxFigMain.java`: CLI entry point (`validate`, `promote`, `release`, `sha256`, `get`, `tables`, `snapshot`; `pull` parked) validating command & arg counts before touching `configDir`.
  - `FluxWpiLogCodec.java`: Zero-WPILib binary `.wpilog` v1.0 reader & writer (with `Writer.flush()`).
  - `FluxSystemSnapshot.java`, `FluxSystemSnapshotParser.java`, `FluxSystemSnapshotEvaluator.java`: 14-metric SystemCore & roboRIO `system-snapshot.txt` capture command (mount-verified `/U`), parser, and watch evaluator (sustained post-warmup trace thresholds & conservative `UNKNOWN` controller defaults).
- [`src/parked/java/frc/lib/fluxfig/FluxFigSheetSync.java`](src/parked/java/frc/lib/fluxfig/FluxFigSheetSync.java): Parked Google Sheets HTTP puller (excluded from `dist/fluxfig.jar`).

## 2. Build, Test & Output Rules
1. **Pure Java 17 Bytecode (`--release 17`, Zero External Dependencies):**
   - Compile with `javac --release 17 -encoding UTF-8 -Xlint:all,-serial -Werror` so `dist/fluxfig.jar` runs on any JDK 17+ runtime.
   - Never import `edu.wpi.first.*`, `org.wpilib.*`, or third-party Maven libraries.
2. **Self-Contained Build Output & File Size Cap:**
   - `scripts/build.sh` and `scripts/build.bat` must write outputs strictly inside `build/` and `dist/fluxfig.jar` (never outside this repository root).
   - Every `.java` file under `src/main/java/` must stay `<= 800` lines and pass `google-java-format --dry-run --set-exit-if-changed`.
3. **Verification Command:**
   ```bash
   ./scripts/build.sh
   ```
