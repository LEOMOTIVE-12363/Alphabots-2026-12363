package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.commands.HoodZeroCommand.HoodZeroCommand;
import frc.robot.commands.IntakeDeployZeroCommand.IntakeDeployZeroCommand;
import frc.robot.commands.match.AutoCommands.AutoCommands;
import frc.robot.commands.match.AutoCommands.BlockAutoBuilder;
import frc.robot.commands.match.DriveCommands.DriveCommands;
import frc.robot.commands.match.FerryCommand.Ferry;
import frc.robot.commands.match.ShootingCommand.Shooting;
import frc.robot.commands.match.ShootingCommand.ShootingConstants;
import frc.robot.generated.TunerConstants;
import frc.robot.simulation.FuelSimulation;
import frc.robot.simulation.MapleSimArena;
import frc.robot.subsystems.Drum.Drum;
import frc.robot.subsystems.FeedPath.FeedPath;
import frc.robot.subsystems.Feeder.Feeder;
import frc.robot.subsystems.Hood.Hood;
import frc.robot.subsystems.Indexer.Indexer;
import frc.robot.subsystems.IntakeDeploy.IntakeDeploy;
import frc.robot.subsystems.IntakeRoller.IntakeRoller;
import frc.robot.subsystems.LED.LED;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.GyroIOSim;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOTalonFX;
import frc.robot.subsystems.vision.Vision;
import frc.robot.util.DashboardControls;
import java.util.Set;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * Unified robot container supporting both the Match (competition, from main) and Demo programs in a
 * single codebase, selectable from Elastic via the "Robot Mode" chooser.
 *
 * <p>Both modes use one Xbox controller on DS port {@value #CONTROLLER_PORT} and share the Match
 * button layout so the driver uses the same controls in both programs:
 *
 * <ul>
 *   <li>RB: Demo shooting (Elastic limits) in Demo; unbound in Match
 *   <li>A: Energy-save shooting in Demo; Manual fixed-setpoint shooting in Match
 *   <li>LT (hold): Intake; RT (hold): Match shoot/ferry auto-aim, Demo reverse eject; LB (hold):
 *       reverse eject; X (hold): Manual in Demo, energy-save auto-aim shooting in Match
 *   <li>Y: Hood + intake-outward homing; D-pad Left: intake-inward homing; B: heading reset (works
 *       while disabled)
 *   <li>D-pad Up/Down: Demo flywheel limit +-5% in Demo; Match kSpeed +-0.01 in Match
 *   <li>Back: cycle LED theme (Demo only); Start: cycle LED idle effect in Demo (Match keeps the
 *       sim-only field reset)
 * </ul>
 *
 * <p>Demo-only effects (LED theme/legacy patterns, dashboard Drive/Turn/Flywheel speed limits,
 * Elastic Hood Angle %) apply ONLY in Demo mode. In Match mode the LED strip and CANdle onboard
 * LEDs instead show solid green when the current pose allows a calibrated HUB scoring shot or a
 * ferry pass back to the alliance side ({@link frc.robot.util.MatchShotReadiness}), red otherwise.
 * Vision AprilTag localization and autonomous routines run ONLY in Match mode. Mode switches from
 * Elastic are honored only while the robot is Disabled.
 */
public class RobotContainer {
  /** Single Xbox controller slot used by both Demo and Match modes (drag pad to DS slot 1). */
  public static final int CONTROLLER_PORT = 1;

  public static final String MODE_CHOOSER_KEY = "Robot Mode";
  public static final String MODE_CHOOSER_TOPIC = "/SmartDashboard/" + MODE_CHOOSER_KEY;

  private static final double K_SPEED_TUNE_STEP = 0.01;
  private static final double DEMO_FLYWHEEL_LIMIT_STEP = 5.0;

  // Shared hardware subsystems (each singleton touched once so motor configs flash at boot).
  private final Drive drive;
  private final Drum drum = Drum.mInstance;
  private final FeedPath feedPath = FeedPath.mInstance;
  private final Feeder feeder = Feeder.mInstance;
  private final Hood hood = Hood.mInstance;
  private final Indexer indexer = Indexer.mInstance;
  private final IntakeDeploy intakeDeploy = IntakeDeploy.mInstance;
  private final IntakeRoller intakeRoller = IntakeRoller.mInstance;
  private final LED led = LED.mInstance;

  // Initialized after Drive.mInstance is set because Vision's periodic reads the drive pose.
  private final Vision vision;

  private final CommandXboxController controller = new CommandXboxController(CONTROLLER_PORT);
  private final LoggedDashboardChooser<Command> autoChooser;
  private final BlockAutoBuilder blockAutoBuilder = new BlockAutoBuilder();
  final LoggedDashboardChooser<String> modeChooser;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    switch (Constants.currentMode) {
      case REAL:
        drive =
            new Drive(
                new GyroIOPigeon2(),
                new ModuleIOTalonFX(TunerConstants.FrontLeft),
                new ModuleIOTalonFX(TunerConstants.FrontRight),
                new ModuleIOTalonFX(TunerConstants.BackLeft),
                new ModuleIOTalonFX(TunerConstants.BackRight));
        break;

      case SIM:
        var driveSimulation = MapleSimArena.getInstance().getDriveSimulation();
        FuelSimulation.configure(driveSimulation);
        drive =
            new Drive(
                new GyroIOSim(driveSimulation.getGyroSimulation()),
                new ModuleIOSim(driveSimulation.getModules()[0]),
                new ModuleIOSim(driveSimulation.getModules()[1]),
                new ModuleIOSim(driveSimulation.getModules()[2]),
                new ModuleIOSim(driveSimulation.getModules()[3]));
        drive.setPose(MapleSimArena.getInstance().getRobotPose());
        break;

      default:
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {});
        break;
    }
    Drive.mInstance = drive;
    vision = Vision.mInstance;

    // Match autonomous routines (used when Match mode is selected; Demo mode has no auto).
    autoChooser = new LoggedDashboardChooser<>("Auto Choices", AutoBuilder.buildAutoChooser());
    autoChooser.addOption("PID Path Only", AutoCommands.pidTestPathAuto());
    autoChooser.addOption("Block Auto (dashboard)", blockAutoBuilder.buildCommand());
    autoChooser.addOption(
        "Drive Wheel Radius Characterization", DriveCommands.wheelRadiusCharacterization(drive));
    autoChooser.addOption(
        "Drive Simple FF Characterization", DriveCommands.feedforwardCharacterization(drive));
    autoChooser.addOption(
        "Drive SysId (Quasistatic Forward)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Drive SysId (Quasistatic Reverse)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
    autoChooser.addOption(
        "Drive SysId (Dynamic Forward)", drive.sysIdDynamic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Drive SysId (Dynamic Reverse)", drive.sysIdDynamic(SysIdRoutine.Direction.kReverse));

    modeChooser = new LoggedDashboardChooser<>(MODE_CHOOSER_KEY);
    modeChooser.addDefaultOption(DashboardControls.MODE_DEMO, DashboardControls.MODE_DEMO);
    modeChooser.addOption(DashboardControls.MODE_MATCH, DashboardControls.MODE_MATCH);

    boolean initialDemo = DashboardControls.isDemoMode();
    selectModeOnChooser(initialDemo ? DashboardControls.MODE_DEMO : DashboardControls.MODE_MATCH);
    applyMode(initialDemo);
    SmartDashboard.putString("Robot Mode Status", "当前: " + (initialDemo ? "Demo" : "Match"));

    configureButtonBindings();
  }

  private boolean isDemoMode() {
    return DashboardControls.isDemoMode();
  }

  private boolean isMatchMode() {
    return DashboardControls.isMatchMode();
  }

  /**
   * Polls the Elastic "Robot Mode" chooser. Call once per robot loop before {@code
   * CommandScheduler.run()}. Switching modes is only allowed while Disabled; an attempt while
   * Enabled is rejected and the chooser is snapped back to the active mode so Elastic shows the
   * truth.
   */
  public void pollRobotMode() {
    modeChooser.periodic();
    String selected = modeChooser.get();
    Boolean desiredDemo = null;
    if (DashboardControls.MODE_DEMO.equals(selected)) {
      desiredDemo = Boolean.TRUE;
    } else if (DashboardControls.MODE_MATCH.equals(selected)) {
      desiredDemo = Boolean.FALSE;
    }
    if (desiredDemo == null || desiredDemo.booleanValue() == DashboardControls.isDemoMode()) {
      return;
    }

    if (!DriverStation.isDisabled()) {
      selectModeOnChooser(
          DashboardControls.isDemoMode()
              ? DashboardControls.MODE_DEMO
              : DashboardControls.MODE_MATCH);
      String status = "切换被拒绝: 请先将机器人置于 Disabled 再切换 Demo / Match";
      SmartDashboard.putString("Robot Mode Status", status);
      Logger.recordOutput("RobotMode/SwitchRejectedWhileEnabled", true);
      return;
    }

    switchMode(desiredDemo.booleanValue());
  }

  private void switchMode(boolean demo) {
    CommandScheduler.getInstance().cancelAll();
    applyMode(demo);
    String status = "已切换至 " + (demo ? "Demo" : "Match") + " 模式";
    SmartDashboard.putString("Robot Mode Status", status);
    SmartDashboard.putString(
        "Active Robot Mode", demo ? DashboardControls.MODE_DEMO : DashboardControls.MODE_MATCH);
    Logger.recordOutput(
        "RobotMode/CurrentMode", demo ? DashboardControls.MODE_DEMO : DashboardControls.MODE_MATCH);
    Logger.recordOutput("RobotMode/SwitchRejectedWhileEnabled", false);
  }

  private void applyMode(boolean demo) {
    DashboardControls.setDemoMode(demo);
    vision.enable();

    if (demo) {
      hood.setDefaultCommand(
          Commands.run(
              () -> hood.setPositionRot(DashboardControls.getHoodTargetDeg() / 360.0), hood));
      drive.setDefaultCommand(
          frc.robot.commands.DriveCommands.DriveCommands.joystickDrive(
              drive,
              () -> -controller.getLeftY() * 0.9,
              () -> -controller.getLeftX() * 0.9,
              () -> -controller.getRightX()));
    } else {
      hood.removeDefaultCommand();
      drive.setDefaultCommand(
          DriveCommands.joystickDrive(
              drive,
              () -> -controller.getLeftY() * 0.9,
              () -> -controller.getLeftX() * 0.9,
              () -> -controller.getRightX()));
    }

    SmartDashboard.putString(
        "Active Robot Mode", demo ? DashboardControls.MODE_DEMO : DashboardControls.MODE_MATCH);
    SmartDashboard.putBoolean("Demo Mode Active", demo);
    SmartDashboard.putBoolean("Match Mode Active", !demo);
  }

  private static void selectModeOnChooser(String name) {
    NetworkTableInstance.getDefault().getEntry(MODE_CHOOSER_TOPIC + "/selected").setString(name);
  }

  private void configureButtonBindings() {
    // ---- Shared buttons (identical behavior in Demo and Match, main layout on port 1) ----
    controller
        .b()
        .onTrue(
            Commands.runOnce(
                    () -> {
                      boolean isFlipped =
                          DriverStation.getAlliance().isPresent()
                              && DriverStation.getAlliance().get() == Alliance.Red;
                      drive.setPose(
                          new Pose2d(
                              drive.getPose().getTranslation(),
                              isFlipped ? Rotation2d.kPi : Rotation2d.kZero));
                    },
                    drive)
                .ignoringDisable(true));

    controller
        .y()
        .onTrue(
            new HoodZeroCommand()
                .alongWith(new IntakeDeployZeroCommand(IntakeDeployZeroCommand.Direction.OUTWARD)));
    controller
        .povLeft()
        .onTrue(new IntakeDeployZeroCommand(IntakeDeployZeroCommand.Direction.INWARD));

    // Reverse eject on RT in Demo only: press requires Enabled (never starts while disabled);
    // release and disable always clear the outputs so a held button cannot latch reverse across
    // disable or a mode switch. In Match, RT runs auto-aim shooting instead.
    controller
        .rightTrigger()
        .and(this::isDemoMode)
        .onTrue(
            new InstantCommand(
                () -> {
                  Indexer.mInstance.setV(-3);
                  Feeder.mInstance.setV(-3);
                }));
    controller
        .rightTrigger()
        .onFalse(
            Commands.runOnce(
                    () -> {
                      Indexer.mInstance.setV(0);
                      Feeder.mInstance.setV(0);
                    })
                .ignoringDisable(true));

    controller
        .leftBumper()
        .onTrue(
            new InstantCommand(
                () -> {
                  Indexer.mInstance.setV(-3);
                  Feeder.mInstance.setV(-3);
                  IntakeRoller.mInstance.setV(-3);
                }));
    controller
        .leftBumper()
        .onFalse(
            Commands.runOnce(
                    () -> {
                      Indexer.mInstance.setV(0);
                      Feeder.mInstance.setV(0);
                      IntakeRoller.mInstance.setV(0);
                    })
                .ignoringDisable(true));

    // ---- Shooting: Match RT shoot/ferry, Demo RB demo shooting, Demo A energy-save ----
    controller.rightTrigger().and(this::isMatchMode).whileTrue(shootOrFerryCommand());
    controller
        .rightBumper()
        .and(this::isDemoMode)
        .whileTrue(new frc.robot.commands.ShootingCommand.Shooting(false));

    controller
        .a()
        .and(this::isDemoMode)
        .whileTrue(new frc.robot.commands.ShootingCommand.Shooting(true));
    controller
        .a()
        .and(this::isMatchMode)
        .whileTrue(new frc.robot.commands.match.ManualCommand.Manual());

    // ---- Intake on LT (hold) ----
    controller
        .leftTrigger(0.1)
        .and(this::isDemoMode)
        .whileTrue(new frc.robot.commands.IntakeCommand.IntakeCommand());
    controller
        .leftTrigger(0.1)
        .and(this::isMatchMode)
        .whileTrue(new frc.robot.commands.match.IntakeCommand.IntakeCommand());

    // ---- X (hold): Manual in Demo, energy-save auto-aim shooting in Match ----
    controller.x().and(this::isDemoMode).whileTrue(new frc.robot.commands.ManualCommand.Manual());
    controller
        .x()
        .and(this::isMatchMode)
        .whileTrue(new Shooting(true, () -> -controller.getLeftY(), () -> -controller.getLeftX()));

    // ---- D-pad Up/Down: Demo flywheel limit % in Demo, Match kSpeed in Match ----
    controller
        .povUp()
        .and(this::isDemoMode)
        .onTrue(
            Commands.runOnce(
                () -> DashboardControls.adjustFlywheelPercent(DEMO_FLYWHEEL_LIMIT_STEP)));
    controller
        .povDown()
        .and(this::isDemoMode)
        .onTrue(
            Commands.runOnce(
                () -> DashboardControls.adjustFlywheelPercent(-DEMO_FLYWHEEL_LIMIT_STEP)));
    controller
        .povUp()
        .and(this::isMatchMode)
        .onTrue(
            Commands.runOnce(
                () ->
                    ShootingConstants.kSpeed.set(
                        ShootingConstants.kSpeed.get() + K_SPEED_TUNE_STEP)));
    controller
        .povDown()
        .and(this::isMatchMode)
        .onTrue(
            Commands.runOnce(
                () ->
                    ShootingConstants.kSpeed.set(
                        ShootingConstants.kSpeed.get() - K_SPEED_TUNE_STEP)));

    // ---- Demo-only LED controls on free buttons (Back / Start) ----
    controller
        .back()
        .and(this::isDemoMode)
        .onTrue(Commands.runOnce(led::cycleTheme).ignoringDisable(true));
    controller
        .start()
        .and(this::isDemoMode)
        .onTrue(Commands.runOnce(led::cycleIdleEffect).ignoringDisable(true));

    // Match Start keeps main's sim-only field reset (no LED action).
    controller
        .start()
        .and(this::isMatchMode)
        .onTrue(
            Commands.runOnce(
                    () -> {
                      if (Constants.currentMode == Constants.Mode.SIM
                          && MapleSimArena.getInstance() != null) {
                        MapleSimArena.getInstance().resetField();
                      }
                    })
                .ignoringDisable(true));
  }

  /** True when the robot is in the alliance shooting zone (where Ferry is inactive). */
  private boolean isInAllianceArea() {
    boolean isRed =
        DriverStation.getAlliance().isPresent()
            && DriverStation.getAlliance().get() == Alliance.Red;
    return FieldLayout.isPoseWithinAllianceZone(isRed, drive.getPose());
  }

  /** Match RT: alliance shooting zone -> HUB Shooting; outside it (Ferry active) -> Ferry pass. */
  private Command shootOrFerryCommand() {
    return Commands.defer(
        () ->
            isInAllianceArea()
                ? new Shooting(false, () -> -controller.getLeftY(), () -> -controller.getLeftX())
                : new Ferry(),
        Set.of(drive, drum, feeder, hood, indexer, intakeDeploy, intakeRoller));
  }

  /**
   * Returns the autonomous command to run. Match mode uses the dashboard "Auto Choices" selection;
   * Demo mode intentionally has no autonomous program (teleop-only demo, as on the demo branch).
   */
  public Command getAutonomousCommand() {
    if (!DashboardControls.isMatchMode()) {
      return null;
    }
    autoChooser.periodic();
    return autoChooser.get();
  }

  /** Dashboard outputs refreshed every loop at 10 Hz from Robot.robotPeriodic. */
  public void updateDashboardOutputs() {
    hood.publishDashboard();
    SmartDashboard.putString(
        "Active Robot Mode",
        DashboardControls.isDemoMode()
            ? DashboardControls.MODE_DEMO
            : DashboardControls.MODE_MATCH);

    // Match-like match information visible in Elastic in BOTH modes (match time from DS).
    SmartDashboard.putNumber("Match Time", Timer.getMatchTime());
    SmartDashboard.putString("Match Phase", matchPhaseName());
    SmartDashboard.putBoolean("Robot Enabled", DriverStation.isEnabled());
    SmartDashboard.putString("Alliance", allianceName());

    if (DashboardControls.isMatchMode()) {
      blockAutoBuilder.publishSelection();
      blockAutoBuilder.updatePrebuild();
    }
  }

  private static String matchPhaseName() {
    if (DriverStation.isAutonomous()) return "Autonomous";
    if (DriverStation.isTeleop()) return "Teleop";
    if (DriverStation.isTest()) return "Test";
    return "Disabled";
  }

  private static String allianceName() {
    if (DriverStation.getAlliance().isEmpty()) return "Unknown";
    return DriverStation.getAlliance().get() == Alliance.Red ? "Red" : "Blue";
  }
}
