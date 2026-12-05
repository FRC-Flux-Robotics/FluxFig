# FluxFig — Standalone CSV Configuration Engine & Cross-Repo Contracts

Pure-Java 17 configuration engine, cross-repository contract library, binary `.wpilog` codec, and offline system-snapshot evaluator (`--release 17`, zero WPILib or external dependencies) for **FRC Team 10413 (FLUX Robotics)** using Git-tracked CSV configuration tables (`parameters.csv`, `mechanisms.csv`, `swerve_modules.csv`, `cameras.csv`, `apriltags.csv`, `batteries.csv`, `releases.csv`, and custom season tables such as `range_table.csv` or `elevator_presets.csv`).

Because `FluxFig` compiles to Java 17 bytecode with zero external dependencies, a single compiled `dist/fluxfig.jar` (`fluxfig-1.0.0.jar`) runs unchanged on both Java 17 (roboRIO) and Java 25 (SystemCore & laptops) across:
- **`Flux-SystemCore-2027`** (WPILib 2027 / JDK 25)
- **`Flux-RoboRIO-2027` & `New_Robot`** (`BackTo2026` roboRIO fallback / JDK 17)
- **`FluxTray.jar`** (Driver Station SSH / mode-switcher / version harvester / Java 17+ bytecode)
- **`FluxProcessor`** (Post-match telemetry & battery analyzer / Java 17+ bytecode)

---

## Key Capabilities
1. **Production Mode (`Mode.PRODUCTION`) vs. Tuning Mode (`Mode.TUNING`) & End-of-Session Version Harvesting:**
   - **Production Mode (Default & Auto-Locked on FMS via `lockProductionOnFms(true)`):** Tables and parameters are locked to validated CSV constants (`0 ns` NetworkTables overhead; dashboard widgets cannot alter robot behavior). Instances created with `FluxFig.loadProduction(...)` remain locked against `mode=TUNING` directives in `active-profile.txt`.
   - **Tuning Mode (`enableTuning(TuningBackend)` or `mode=TUNING` in `active-profile.txt`):** Publishes `@FluxFig.Tunable` record columns (e.g., `/FluxFig/Tuning/range_table/MID/shooterRps`) and operational parameters to the dashboard while excluding structural hardware/safety keys (`STRUCTURAL_PARAMETER_KEYS`, `STRUCTURAL_MECHANISM_COLUMNS`, `STRUCTURAL_SWERVE_COLUMNS`).
   - **Live Poll & Atomic Temporary RAM Snapshot (`pollTuning()`):** Validates incoming dashboard values (rejecting non-numeric/non-finite/invalid edits before applying), updates in-memory parameter and relational table cells on the fly, and atomically writes `/tmp/fluxfig-tuned-snapshot.txt` (RAM disk — wiped on reboot, never mutating `/home/lvuser/deploy/configs/*.csv` behind Git's back).
   - **End-of-Session Harvest & Version Promotion (`promoteSnapshotToDirectory` / CLI `promote`):** `FluxTray` (or CLI) pulls `/tmp/fluxfig-tuned-snapshot.txt`, applies all tuned diffs to the laptop's Git-tracked `.csv` files (preserving `#` comments and custom columns), validates via `validateStrict()`, and appends the next `vN` release row to `releases.csv` with an auto-generated diff summary.
2. **Unified Preset Lookup & Continuous Distance Interpolation (`getRowByKey`, `interpolateTable`):**
   - A single relational table (`range_table.csv` or `elevator_presets.csv`) powers both **named button presets** and **continuous distance interpolation** (rejecting non-finite `xValue` inputs), eliminating split-brain between preset tuning and auto-ranging.
3. **Git-Tracked CSV Workflow (Google Sheets Sync Parked):**
   - Production, practice, and CI workflows load exclusively from Git-tracked `deploy/configs/*.csv` bundles validated with `validateStrict()`.
   - Legacy Google Sheets HTTP sync (`FluxFigSheetSync`) is parked under `src/parked/java/frc/lib/fluxfig/FluxFigSheetSync.java` and excluded from `dist/fluxfig.jar` (`fluxfig.jar pull` reports parked status and exits non-zero).
4. **1-Cell SystemCore ↔ roboRIO Fallback & Hierarchical Profile Inheritance (`<Profile>:<Overlay> -> <Profile> -> DEFAULT`):**
   - Switch profiles between SystemCore (`SYSTEMCORE_2027`) and roboRIO 2.0 + CANivore (`ROBORIO_CANIVORE_2026`) by changing `controllerProfile` or activating `:roborio_fallback`.
   - Automatically remaps `MechanismSpec.canBus()` across profile overlays (`can_s0` → `swerveCanBus`/`driveCanBus`, `can_s2` → `mechCanBus`, `can_s4` → `auxCanBus`, or symbolic `$swerveCanBus`/`$mechCanBus` references) without duplicating rows in `mechanisms.csv`.
   - Profile-specific table overrides stay strictly isolated per profile and never leak onto `DEFAULT` rows inherited by sibling robots.
5. **Cross-OS Deterministic `ConfigSHA256`, `.wpilog` Snapshot Re-Hydration & RFC-4180 CSV Codec:**
   - Normalizes `\r\n`, `\n`, and UTF-8 BOM (`\uFEFF`) so Windows Driver Station laptops and Linux controllers compute the exact same 8-character `ConfigSHA256` digest.
   - Supports RFC-4180 multiline quoted fields, preserved whitespace inside quoted cells, overlay profiles containing colons (`FUEL:snappy`) in snapshots, and `#`-comment/header preservation on write-back.
   - `reload()` validates candidate CSVs via `validateStrict()` and verifies `active-profile.txt`'s `expectedConfigSha256` before swapping live maps.
6. **Hardware Safety Validator (`validateStrict()`):**
   - Enforces `(0, 60.0] A` stator/slip current limits and `(0, 40.0] A` supply limits across `mechanisms.csv`, `parameters.csv`, and live overrides.
   - Enforces strict operational parameter bounds: `maxLinearSpeedMps` in `[0.25, 6.0]`, `maxAngularSpeedRadPerSec` in `[0.5, 12.0]`, `shopLengthMeters`/`shopWidthMeters`/`fieldLengthMeters`/`fieldWidthMeters > 1.0`, `loopPeriodMs` exact integer in `[1, 100]`, and `auxCanBus = rio` on roboRIO profiles (`can_s4` or `rio` on SystemCore).
   - Rejects unknown behavioral preset keys not present in base `parameters.csv`.
   - Blocks odd-numbered SystemCore SPI-shared CAN FD ports (`can_s1`, `can_s3`) across raw and profile-resolved CAN buses.
   - Validates `gravityType` (`NONE`, `ELEVATOR_STATIC`, `ARM_COSINE`), CAN IDs in `[0, 62]`, positive `gearRatio`, non-negative finite `moiKgM2`, mechanism soft limits (`minPosRot <= maxPosRot`), `apriltags.csv` layout (unique non-negative integer `id`, finite pose, `zMeters` in `[-0.5, 5.0]`), cross-table CAN ID collisions (`mechanisms.csv`, `swerve_modules.csv`, `pigeonId`), SystemCore USB camera `portIndex in [0, 3]`, finite 6-DOF camera transforms, and battery $R_{\text{int}}$ thresholds.
7. **Shared Cross-Repo Contracts & JSON Utilities (`FluxContracts`, `FluxJson`):**
   - `FluxContracts` defines canonical paths/filenames (`/tmp/flux-robot-state`, `run-meta.json`, `tray-run-meta.json`, `manifest.json`, `system-snapshot.txt`, `/tmp/fluxfig-tuned-snapshot.txt`, `deploy-stamp.json`) and fail-closed `RobotStateHeartbeat`, `PackageManifest`, and `RunMeta` records with zero silent defaults.
   - `FluxJson` provides RFC-8259 string escaping, finite double formatting (`NaN`/`Infinity` → `null`), and flat-object JSON parsing with typed getters.

---

## Built-In CSV Schemas

| File | Type | Columns & Units |
| :--- | :--- | :--- |
| **`parameters.csv`** | Key-Value Matrix (`key` in col 0) | `key,DEFAULT,<Profile>,<Profile>:<Overlay>,...` (Canonical keys: `controllerProfile`, `loopPeriodMs`, `swerveCanBus`, `mechCanBus`, `auxCanBus`, `visionBackend`, `coordinateSystem`, `simulateMissingMechanisms`, `maxLinearSpeedMps`, `maxAngularSpeedRadPerSec`, `driveStatorLimitAmps`, `driveSupplyLimitAmps`, `driveSlipCurrentAmps`, `brownoutShedThresholdVolts`, `shopLengthMeters`, `shopWidthMeters`, optional `fieldLengthMeters`, `fieldWidthMeters`) |
| **`mechanisms.csv`** | Relational Table (`MechanismSpec`) | `robot,mechanism,motorId,canBus,statorLimitAmps,supplyLimitAmps,slipCurrentAmps,gravityType,kP,kI,kD,kS,kV,kA,kG,minPosRot,maxPosRot` *(+ optional `@DefaultValue` columns: `followerMotorId=-1,invertFollower=false,motorInverted=false,gearRatio=1.0,moiKgM2=0.0`)* |
| **`swerve_modules.csv`** | Relational Table | `robot,corner,driveMotorId,turnMotorId,cancoderId,encoderOffsetRot,invertDrive,invertTurn` |
| **`cameras.csv`** | Relational Table (`CameraSpec`) | `robot,cameraName,portIndex,xMeters,yMeters,zMeters,rollDeg,pitchDeg,yawDeg,stdDevScalar` |
| **`apriltags.csv`** | Relational Table (`AprilTagSpec`) | `id,xMeters,yMeters,zMeters,rollDeg,pitchDeg,yawDeg` |
| **`batteries.csv`** | Relational Table (`BatterySpec`) | `batteryName,qrCode,purchaseYear,nominalRintMilliOhms,maxAllowedRintMilliOhms` |
| **`releases.csv`** | Release Ledger (`ReleaseEntry`) | `version,configSha256,timestamp,author,notes` *(excluded from altering active `ConfigSHA256`)* |
| **Any `<season_table>.csv`** | Schema-Free Relational Table | Arbitrary column headers mapped by name to season Java `record` classes via `bindTable`, `getRowByKey`, and `interpolateTable` |
| **`active-profile.txt`** | `FluxTray` Config Directive | `<profile>\nmode=PRODUCTION\|TUNING\nConfigSHA256=<8-hex>\nchannel=STABLE\|EXPERIMENTAL\npreset=<name>` |

---

## Internal Package Architecture (`frc.lib.fluxfig`)

Every source file in `src/main/java/frc/lib/fluxfig/` is strictly `<= 800` lines:

| Class | Visibility | Responsibility |
| :--- | :--- | :--- |
| [`FluxFig.java`](src/main/java/frc/lib/fluxfig/FluxFig.java) | `public final` | Public facade, unified structural key sets, typed spec records (`MechanismSpec`, `CameraSpec`, `BatterySpec`, `AprilTagSpec`, `ReleaseEntry`), and profile hierarchy resolution |
| [`FluxFigStore.java`](src/main/java/frc/lib/fluxfig/FluxFigStore.java) / [`FluxFigQueries.java`](src/main/java/frc/lib/fluxfig/FluxFigQueries.java) | package-private | Disk load, fail-closed validated reload, built-in spec hydration, typed queries, CSV write-back, release recording, and clock-injected `promoteSnapshotToDirectory` |
| [`FluxFigTuning.java`](src/main/java/frc/lib/fluxfig/FluxFigTuning.java) | package-private | `Mode.TUNING` topic publishing, structural guards, validated `pollTuning()`, FMS lockout, and atomic RAM-disk snapshot writes |
| [`FluxFigCsvCodec.java`](src/main/java/frc/lib/fluxfig/FluxFigCsvCodec.java) / [`FluxFigTableSerializer.java`](src/main/java/frc/lib/fluxfig/FluxFigTableSerializer.java) | package-private | RFC-4180 multiline quoted CSV parser, cross-OS `ConfigSHA256`, strict behavioral preset merger, and comment-preserving table serializers |
| [`FluxFigSnapshotCodec.java`](src/main/java/frc/lib/fluxfig/FluxFigSnapshotCodec.java) | package-private | `.wpilog` effective snapshot serializer/parser (colon-safe overlay profiles), `active-profile.txt` directive codec, and diff summaries |
| [`FluxFigRecordBinder.java`](src/main/java/frc/lib/fluxfig/FluxFigRecordBinder.java) | package-private | Reflective Java `record` binder, profile-isolated cell override resolution, `@RowKey` lookup, and finite-guarded piecewise linear interpolation |
| [`FluxFigValidator.java`](src/main/java/frc/lib/fluxfig/FluxFigValidator.java) | package-private | Strict safety validator orchestrator delegating to `FluxFigParameterValidator`, `FluxFigMechanismValidator`, and `FluxFigTableValidator` |
| [`FluxContracts.java`](src/main/java/frc/lib/fluxfig/FluxContracts.java) | `public final` | Single source of truth for cross-repo filenames, keys, `RobotStateHeartbeat`, `PackageManifest`, and `RunMeta` |
| [`FluxJson.java`](src/main/java/frc/lib/fluxfig/FluxJson.java) | `public final` | Shared RFC-8259 JSON escaping, finite double formatting, and flat-object tokenizer |
| [`FluxFigMain.java`](src/main/java/frc/lib/fluxfig/FluxFigMain.java) | `public final` | Standalone CLI entry point (`validate`, `promote`, `release`, `sha256`, `get`, `tables`, `snapshot`; `pull` parked) |
| [`FluxWpiLogCodec.java`](src/main/java/frc/lib/fluxfig/FluxWpiLogCodec.java) | `public final` | Zero-WPILib binary `.wpilog` v1.0 reader & writer (with explicit `Writer.flush()`) |
| [`FluxSystemSnapshot.java`](src/main/java/frc/lib/fluxfig/FluxSystemSnapshot.java) | `public final` | Shared 14-metric SystemCore & roboRIO `system-snapshot.txt` capture script, delegating parsing to `FluxSystemSnapshotParser` and evaluation to `FluxSystemSnapshotEvaluator` |

---

## Building & Running CLI
```bash
# Linux / macOS:
./scripts/build.sh

# Windows:
scripts\build.bat

# Validate a robot's deploy/configs/ folder:
java -jar dist/fluxfig.jar validate ../Flux-RoboRIO-2027/src/main/deploy/configs

# Harvest a tuned snapshot (/tmp/fluxfig-tuned-snapshot.txt) into laptop CSVs & mint next vN release:
java -jar dist/fluxfig.jar promote /tmp/fluxfig-tuned-snapshot.txt ../Flux-RoboRIO-2027/src/main/deploy/configs drive-team "Tuned MID shot"

# Record a release tag in releases.csv for the current validated ConfigSHA256:
java -jar dist/fluxfig.jar release ../Flux-RoboRIO-2027/src/main/deploy/configs auto drive-team "Baseline shop config"

# Resolve a parameter with fallback inheritance:
java -jar dist/fluxfig.jar get ../Flux-RoboRIO-2027/src/main/deploy/configs COMP_2027:roborio_fallback swerveCanBus

# List discovered relational tables and row counts:
java -jar dist/fluxfig.jar tables ../Flux-RoboRIO-2027/src/main/deploy/configs

# Print full deterministic .wpilog snapshot:
java -jar dist/fluxfig.jar snapshot ../Flux-RoboRIO-2027/src/main/deploy/configs COMP_2027
```

---

## `FluxTray` Integration Notes (Config Switching, Restart & Version Promotion)

1. **Config & Mode Switching (`PRODUCTION` ↔ `TUNING`) Requires Robot Code Restart for Boot-Time Hardware Gains:**
   - Guarded by `RobotSafetyLockout` and robot-side `/tmp/flux-robot-state` (blocked whenever the robot is `Enabled` or connected to `FMS`), `FluxTray` pushes validated CSVs and writes `FluxFig.formatActiveProfileDirective(profile, mode, configSha256, channel, preset)` to `deploy/configs/active-profile.txt`.
   - Because TalonFX PID/FF slots, current limits, swerve geometry, and CAN IDs are configured at robot boot, pushing new CSV configs or switching presets requires restarting robot code (`frcKillRobot.sh`) so every subsystem cleanly initializes from the new validated bundle.
   - `FluxFig.reloadIfChanged()` remains available for explicit in-process reloads when disabled (validating candidate CSVs and checking `expectedConfigSha256` before swapping live maps).
2. **Harvesting Tuned Parameters into a New Release (`vN+1`):**
   - While in `Mode.TUNING`, the robot atomically writes live parameter and `@FluxFig.Tunable` relational table edits to `/tmp/fluxfig-tuned-snapshot.txt` via `fig.pollTuning()` / `fig.writeTunedSnapshot(...)`.
   - `FluxTray` pulls `/tmp/fluxfig-tuned-snapshot.txt` over SSH and calls `FluxFig.promoteSnapshotToDirectory(snapshotText, hubConfigsDir, author, notes)` to update the laptop's CSVs, validate via `validateStrict()`, and append `vN+1` to `releases.csv`.
3. **Re-Upload & Lock to `PRODUCTION` After Promotion:**
   - After promotion succeeds, `FluxTray` deletes `/tmp/fluxfig-tuned-snapshot.txt` on the robot, pushes the newly minted `vN+1` CSV bundle with `mode=PRODUCTION`, and restarts robot code so the robot boots into the locked, versioned `vN+1` release.
