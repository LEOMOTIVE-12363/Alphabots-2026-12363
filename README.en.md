**English** | [简体中文](README.md)

# FRC 12363 LEOMOTIVE · 2026 "REBUILT" Robot Code

![Java](https://img.shields.io/badge/Java-17-ED8B00?logo=openjdk&logoColor=white)
![WPILib](https://img.shields.io/badge/WPILib-2026-6E3496)
![AdvantageKit](https://img.shields.io/badge/AdvantageKit-26.0.2-1D9BF0)
![Phoenix 6](https://img.shields.io/badge/CTRE_Phoenix_6-TalonFX%20%2F%20Pigeon%20%2F%20CANrange-D2222D)
![maple-sim](https://img.shields.io/badge/maple--sim-0.4.0--beta-2EA043)

Robot code maintained by FIRST® Robotics Competition team [**12363 LEOMOTIVE**](https://github.com/LEOMOTIVE-12363) for the 2026 game **REBUILT**. Built on **Alphabots 8810's robot and open-source code**, independently maintained and improved by LEOMOTIVE. Technical foundation: Java 17 · WPILib command-based · AdvantageKit TalonFX swerve template.

## Unified dual-mode: Demo and Match in one codebase

This repository combines the former demo and competition code lines into a single program maintained on **`main`** and switched at runtime from **Elastic Dashboard**. It **defaults to Demo on first boot**; subsequent mode switches are persisted across power cycles and restored on boot:

| Mode | Elastic `Robot Mode` value | Behavior |
|---|---|---|
| **Demo** | `Demo` | Demo shooting (`Shooting` driven by Elastic `Flywheel Speed Limit (%)` and `Hood Angle (%)`, no auto-aim), Demo `Manual` and `IntakeCommand`; LED strip themes/effects active; Drive / Turn / Flywheel dashboard speed limits active; `Back` / `Start` cycle LED theme / idle effect; vision pose fusion enabled (same as Match); no autonomous routines (teleop-only) |
| **Match** | `Match` | Competition shooting (Limelight vision-fused odometry pose, distance-based flywheel/hood tables and heading alignment toward HUB; hold RT to shoot, `Ferry` on RT outside the HUB alliance area; hold X for energy-save `Shooting(true)`), Match `IntakeCommand`; vision enabled; autonomous routines (`Auto Choices`: PathPlanner autos + `Block Auto`) enabled; **LED strip and CANdle onboard LEDs show position action readiness (solid green = calibrated HUB scoring shot or in-range ferry pass zone, solid red = outside calibrated zones)**, **all dashboard Drive/Turn/Flywheel/Hood percentage limits ignored (forced to 1.0 scale)** |

Switching rules and safety:

- **Branch model**: **`main` is the sole long-term branch** (and the GitHub default branch). The former `demo` branch is retired and deleted; Demo vs Match is never selected by git branch. Day-to-day changes land via short-lived feature branches (`feat/`, `fix/`, `docs/`) merged into `main`, then deleted.
- Switch via the `Robot Mode` chooser in Elastic (`/SmartDashboard/Robot Mode`, options `Demo` / `Match`). The selection is power-cycle persistent through `DashboardSettingsFile` (`/home/lvuser/dashboard-settings.txt`).
- **Mode changes are only applied while the robot is Disabled.** Changes requested while Enabled are rejected and the chooser snaps back to the active mode, with the reason published on `/SmartDashboard/Robot Mode Status`. Switching cancels all running commands before applying new-mode defaults.
- Both modes use one Xbox controller on **Driver Station slot 1 (port 1)** (`CommandXboxController(1)`). Drag the controller to **slot 1** in Driver Station.

## Unified button map (port 1, main-based positions with mode-specific actions)

| Button | Action (Demo / Match) |
|---|---|
| Left X/Y, Right X | Field-relative translation / rotation (Demo keeps straight-line heading hold & startup steer alignment; Match uses main drive) |
| **RB (right bumper) hold** | Demo: `Shooting(false)` demo shot; Match: unbound (no action) |
| **A hold** | Demo: `Shooting(true)` energy-save demo shot; Match: unbound (no action) |
| **LT (left trigger) hold** | Intake (`IntakeCommand`, release stops) |
| **RT (right trigger) hold** | Demo: Indexer + Feeder reverse eject (-3V), zero on release; Match: auto-aim `Shooting` on the HUB alliance side / auto-aim `Ferry` outside it (release stops). Release and Disable both force outputs to zero |
| **LB (left bumper) hold** | IntakeRoller + Indexer + Feeder reverse (-3V) eject, zero on release; also cleared on Disable |
| **X hold** | Demo: `Manual` (fixed tunable speed/angle); Match: energy-save auto-aim shooting `Shooting(true, ...)` (release stops) |
| **Y press** | Hood homing + IntakeDeploy outward homing (current-spike hard-stop detection) |
| **D-pad Left press** | IntakeDeploy inward homing |
| **B press** | Reset heading to 0° (180° on Red), keep position (works while Disabled too) |
| **D-pad Up / Down** | Demo: Flywheel Speed Limit % ±5%; Match: `kSpeed` ±0.01 |
| **Back press** | Demo only: cycle LED theme (also works while Disabled) |
| **Start press** | Demo: cycle LED idle effect (also works while Disabled); Match: sim-only field reset (no-op on real robot) |

> Motor-moving homing commands (`Y`, `D-pad Left`) follow FRC motor safety: motor controllers cannot output while Disabled, so run homing **Enabled in Teleop with the mechanism clear**. `B` heading reset only changes odometry and is safe while Disabled.

## Elastic layout (`elastic-layout-1225.json`)

Import `elastic-layout-1225.json` into Elastic and connect to the robot or simulation NetworkTables:

1. **`DriverDashboard`** — large `Robot Mode` selector at top-left, `Active Robot Mode` and switch status; **Match Time** (`/SmartDashboard/Match Time`), `Match Phase`, `Alliance`, `Robot Enabled`, Shift info and Shift remaining time; `Auto Choices`, `drumReady` / `hoodReady` / `aimReady`, `Field` widget, `BlockAuto` choosers and Drum speeds.
2. **`Demo`** — dedicated Demo board: mode selector & Match Time, all Demo limits/inputs (Drive/Turn/Flywheel Speed Limit %, Hood Angle %, Force Feed Timeout s, LED Brightness %) with effective readouts, LED choosers and status, and the operator action / feed panel. In Match mode these limits have no effect and LED status reads `Green` / `Red` (`Off` when brightness is 0). Match green requires (`MatchShotReadiness`): robot enabled, inside own `ALLIANCE ZONE` (not behind the HUB net / neutral zone, per G407), HUB distance inside calibrated table range (2.118–5.06 m), flywheel within ±1.0 rot/s of the distance-table target, hood within tolerance, aimed at the HUB, and chassis stopped. `/SmartDashboard/LED Shot Ready` and `LED Shot Blocked Reason` are also published.
3. **`LED Preview`** — standalone theme/animation color previews (independent of real-strip output).

## Build, simulation & deploy

```bash
./gradlew build          # compile + spotless check + all JUnit tests
./gradlew spotlessApply  # auto-format (Google Java Format / JSON / Gradle)
./gradlew simulateJava   # desktop sim (maple-sim physics)
./gradlew deploy         # deploy to roboRIO
```

Without a system-wide JDK on macOS, use WPILib's bundled JDK 17:
```bash
JAVA_HOME=$HOME/wpilib/2026/jdk ./gradlew build
```

## Code structure

- `src/main/java/frc/robot/RobotContainer.java` — unified container: shared subsystem singletons, port 1 bindings, `Robot Mode` chooser & Disabled-only switching, mode-specific default commands and vision/LED behavior.
- `src/main/java/frc/robot/commands/` (excluding `match`) — **Demo command set** (`Shooting`, `Manual`, `IntakeCommand`, heading-hold `DriveCommands`, etc.).
- `src/main/java/frc/robot/commands/match/` — **Match command set**, self-contained in a `match` subpackage (`Shooting` auto-aim, `Ferry`, `AutoCommands`, `BlockAutoBuilder`, etc.).
- `src/main/java/frc/robot/subsystems/` — shared subsystem singletons (`drive`, `Drum`, `Hood`, `LED`, ...) plus `vision/Vision`. `Drive` and `DashboardControls` gate dashboard limits and startup align by mode; `LED` shows red/green shot readiness in Match mode (rule in `util/MatchShotReadiness.java`) without overwriting saved theme selections.
- `src/main/java/frc/robot/util/DashboardControls.java` — settings persistence and Demo/Match gating.

## Acknowledgements & License

- [FRC 8810 Alphabots](https://github.com/Alphabots-8810/8810-2026-offseason) — original robot and upstream code
- [WPILib](https://docs.wpilib.org) · [AdvantageKit](https://docs.advantagekit.org) / [Mechanical Advantage](https://github.com/Mechanical-Advantage) · [maple-sim](https://github.com/Shenzhen-Robotics-Alliance/maple-sim) · [CTRE Phoenix 6](https://v6.docs.ctr-electronics.com) · [Elastic Dashboard](https://github.com/Gold872/elastic-dashboard)

MIT (see `LICENSE`, plus WPILib and AdvantageKit licenses).
