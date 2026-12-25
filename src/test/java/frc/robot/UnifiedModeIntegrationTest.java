package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.AddressableLEDBuffer;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.lib.rebuilt.ShiftUtil;
import frc.robot.commands.match.ShootingCommand.ShootingConstants;
import frc.robot.simulation.MapleSimArena;
import frc.robot.subsystems.Drum.Drum;
import frc.robot.subsystems.Feeder.Feeder;
import frc.robot.subsystems.Hood.Hood;
import frc.robot.subsystems.Indexer.Indexer;
import frc.robot.subsystems.IntakeDeploy.IntakeDeploy;
import frc.robot.subsystems.IntakeRoller.IntakeRoller;
import frc.robot.subsystems.LED.LED;
import frc.robot.subsystems.LED.LEDPattern;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.vision.Vision;
import frc.robot.util.BallFlowTracker;
import frc.robot.util.DashboardControls;
import frc.robot.util.DashboardControlsTestUtil;
import frc.robot.util.MatchShotReadiness;
import frc.robot.util.OperatorStatus;
import java.lang.reflect.Field;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * Full integration of the unified Demo / Match container: real RobotContainer bindings on port 1,
 * real CommandScheduler, Elastic "Robot Mode" chooser over NetworkTables, DriverStationSim enable
 * state, and maple-sim drive physics.
 */
class UnifiedModeIntegrationTest {
  private static final double EPS = 1e-4;

  // Xbox HID indices (1-based buttons, 0-based axes).
  private static final int PORT = RobotContainer.CONTROLLER_PORT;
  private static final int BUTTON_A = 1;
  private static final int BUTTON_B = 2;
  private static final int BUTTON_X = 3;
  private static final int BUTTON_Y = 4;
  private static final int BUTTON_RB = 6;
  private static final int BUTTON_BACK = 7;
  private static final int BUTTON_START = 8;
  private static final int AXIS_LEFT_TRIGGER = 2;
  private static final int AXIS_RIGHT_TRIGGER = 3;

  private static final CommandScheduler SCHEDULER = CommandScheduler.getInstance();
  private static final NetworkTableInstance NT = NetworkTableInstance.getDefault();

  private static EventLoopHolder previousLoopHolder;
  private static RobotContainer container;
  private static int dashboardCounter;
  private static LoggedDashboardChooser<?> ledPatternChooser;
  private static LoggedDashboardChooser<?> ledEffectChooser;
  private static LoggedDashboardChooser<String> modeChooser;

  @TempDir static Path tempDir;

  private static final class EventLoopHolder {
    final edu.wpi.first.wpilibj.event.EventLoop loop;

    EventLoopHolder(edu.wpi.first.wpilibj.event.EventLoop loop) {
      this.loop = loop;
    }
  }

  @BeforeAll
  static void setUpClass() {
    HAL.initialize(500, 0);
    SimHooks.pauseTiming();
    previousLoopHolder = new EventLoopHolder(SCHEDULER.getActiveButtonLoop());
    SCHEDULER.cancelAll();
    SCHEDULER.setActiveButtonLoop(SCHEDULER.getDefaultButtonLoop());
    SCHEDULER.getDefaultButtonLoop().clear();

    DriverStationSim.resetData();
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    DriverStationSim.notifyNewData();

    DashboardControlsTestUtil.useSettingsFile(tempDir.resolve("boot.txt"));
    DashboardControls.setDemoMode(true);
    DashboardControls.applySavedSettings();

    container = new RobotContainer();
    ledPatternChooser = ledChooser("patternChooser");
    ledEffectChooser = ledChooser("effectChooser");
    modeChooser = container.modeChooser;
    connectController(PORT);
  }

  @BeforeEach
  void resetState() {
    SCHEDULER.cancelAll();
    resetJoystick(PORT);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    DashboardControlsTestUtil.resetDefaults();
    DashboardControlsTestUtil.refresh();
    BallFlowTracker.resetForTest();
    BallFlowTracker.setClockForTest(null);
    OperatorStatus.resetForTest();
    OperatorStatus.setClockForTest(null);

    DashboardControlsTestUtil.useSettingsFile(
        tempDir.resolve("test-" + System.nanoTime() + ".txt"));
    switchToModeSynced(DashboardControls.MODE_DEMO);
    selectLedPattern(LEDPattern.MARIGOLD_BRIDGE.getDashboardName());
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    Drive.mInstance.setPose(new Pose2d(3.0, 4.0, Rotation2d.kZero));
    settle(8);
  }

  @AfterEach
  void tearDownMethod() {
    Vision.mInstance.disable();
    SCHEDULER.cancelAll();
    resetJoystick(PORT);
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
  }

  @AfterAll
  static void tearDownClass() {
    Vision.mInstance.disable();
    DashboardControls.setDemoMode(true);
    writeModeSelected(DashboardControls.MODE_DEMO);
    selectLedPattern(LEDPattern.MARIGOLD_BRIDGE.getDashboardName());
    settle(4);

    SCHEDULER.cancelAll();
    SCHEDULER.getDefaultButtonLoop().clear();
    if (Drive.mInstance != null) {
      SCHEDULER.unregisterSubsystem(Drive.mInstance);
      Drive.mInstance = null; // ShootingTest expects Drive.mInstance to be null outside its owner
    }
    SCHEDULER.setActiveButtonLoop(previousLoopHolder.loop);

    DriverStationSim.resetData();
    DriverStationSim.setDsAttached(false);
    DriverStationSim.setEnabled(false);
    DriverStationSim.setAllianceStationId(AllianceStationID.Unknown);
    DriverStationSim.notifyNewData();
    DashboardControlsTestUtil.resetDefaults();
    DashboardControlsTestUtil.clearSettingsFile();
    BallFlowTracker.resetForTest();
    BallFlowTracker.setClockForTest(null);
    OperatorStatus.resetForTest();
    OperatorStatus.setClockForTest(null);
  }

  private static void stepRobot() {
    DriverStationSim.notifyNewData();
    ledPatternChooser.periodic();
    ledEffectChooser.periodic();
    DashboardControlsTestUtil.refresh();
    container.pollRobotMode();
    SCHEDULER.run();
    OperatorStatus.update();
    if (++dashboardCounter >= 5) {
      dashboardCounter = 0;
      container.updateDashboardOutputs();
      OperatorStatus.publish(RobotContainer.CONTROLLER_PORT);
      ShiftUtil.publishShiftInfo();
    }
    DashboardControls.persistIfChanged();
    SmartDashboard.updateValues();
    NT.flush();
    SimHooks.stepTiming(0.02);
    MapleSimArena.getInstance().simulationPeriodic();
  }

  private static void settle(int loops) {
    for (int i = 0; i < loops; i++) {
      stepRobot();
    }
  }

  private static void connectController(int port) {
    DriverStationSim.setJoystickIsXbox(port, true);
    DriverStationSim.setJoystickAxisCount(port, 6);
    DriverStationSim.setJoystickButtonCount(port, 10);
    DriverStationSim.setJoystickPOVCount(port, 1);
    resetJoystick(port);
    stepRobot();
  }

  private static void resetJoystick(int port) {
    for (int axis = 0; axis < 6; axis++) {
      DriverStationSim.setJoystickAxis(port, axis, 0.0);
    }
    for (int button = 1; button <= 10; button++) {
      DriverStationSim.setJoystickButton(port, button, false);
    }
    DriverStationSim.setJoystickPOV(port, 0, -1);
  }

  private static void press(int button) {
    DriverStationSim.setJoystickButton(PORT, button, true);
    settle(2);
  }

  private static void release(int button) {
    DriverStationSim.setJoystickButton(PORT, button, false);
    settle(3);
  }

  private static void pressRightTrigger() {
    DriverStationSim.setJoystickAxis(PORT, AXIS_RIGHT_TRIGGER, 1.0);
    settle(3);
  }

  private static void releaseRightTrigger() {
    DriverStationSim.setJoystickAxis(PORT, AXIS_RIGHT_TRIGGER, 0.0);
    settle(4);
  }

  private static void writeModeSelectedRaw(String mode) {
    NT.getEntry(RobotContainer.MODE_CHOOSER_TOPIC + "/selected").setString(mode);
    SmartDashboard.updateValues();
    NT.flush();
  }

  private static void writeModeSelected(String mode) {
    writeModeSelectedRaw(mode);
    settle(6);
  }

  /**
   * Switches to target mode via the real Elastic chooser while Disabled and waits for full sync.
   */
  private static void switchToModeSynced(String mode) {
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    settle(3);
    writeModeSelectedRaw(mode);
    for (int i = 0; i < 50; i++) {
      settle(1);
      boolean stateOk = DashboardControls.isDemoMode() == DashboardControls.MODE_DEMO.equals(mode);
      boolean chooserOk = mode.equals(modeChooser.getSendableChooser().getSelected());
      boolean dashOk = mode.equals(SmartDashboard.getString("Active Robot Mode", ""));
      if (stateOk && chooserOk && dashOk) {
        settle(2);
        return;
      }
    }
    throw new AssertionError(
        "mode did not sync to "
            + mode
            + ": demoMode="
            + DashboardControls.isDemoMode()
            + " sendable="
            + modeChooser.getSendableChooser().getSelected()
            + " nt="
            + NT.getEntry(RobotContainer.MODE_CHOOSER_TOPIC + "/selected").getString(""));
  }

  private static LoggedDashboardChooser<?> ledChooser(String fieldName) {
    try {
      Field f = LED.class.getDeclaredField(fieldName);
      f.setAccessible(true);
      return (LoggedDashboardChooser<?>) f.get(LED.mInstance);
    } catch (ReflectiveOperationException e) {
      throw new IllegalStateException(e);
    }
  }

  private static void selectModeDisabled(String mode) {
    switchToModeSynced(mode);
  }

  private static void selectLedPattern(String dashboardName) {
    NT.getEntry(LED.PATTERN_SETTING_KEY + "/selected").setString(dashboardName);
    SmartDashboard.updateValues();
    NT.flush();
    settle(3);
  }

  @Test
  void bootsInDemoWithPort1DriveAndVisionEnabled() {
    selectModeDisabled(DashboardControls.MODE_MATCH);
    selectModeDisabled(DashboardControls.MODE_DEMO);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    settle(2);
    assertTrue(DashboardControls.isDemoMode());
    assertEquals(DashboardControls.MODE_DEMO, SmartDashboard.getString("Active Robot Mode", ""));
    assertTrue(Vision.mInstance.getEnabled(), "vision enabled in Demo as well as Match");

    // Port 1 left stick forward moves chassis forward in Demo.
    Drive.mInstance.setPose(new Pose2d(3.0, 4.0, Rotation2d.kZero));
    settle(5);
    double x0 = Drive.mInstance.getPose().getX();
    DriverStationSim.setJoystickAxis(PORT, 1, -0.8);
    settle(45);
    DriverStationSim.setJoystickAxis(PORT, 1, 0.0);
    settle(10);
    assertTrue(
        Drive.mInstance.getPose().getX() > x0 + 0.2, "port 1 left stick should drive chassis");

    selectModeDisabled(DashboardControls.MODE_MATCH);
    assertTrue(DashboardControls.isMatchMode());
    assertEquals(DashboardControls.MODE_MATCH, SmartDashboard.getString("Active Robot Mode", ""));
    assertTrue(Vision.mInstance.getEnabled());
  }

  @Test
  void speedLimitsApplyInDemoAndAreBypassedInMatch() {
    DashboardControlsTestUtil.set("Drive Speed Limit (%)", 25.0);
    DashboardControlsTestUtil.set("Turn Speed Limit (%)", 30.0);
    DashboardControlsTestUtil.set("Flywheel Speed Limit (%)", 20.0);
    settle(2);
    assertEquals(0.25, DashboardControls.getDriveScale(), EPS);
    assertEquals(0.3, DashboardControls.getTurnScale(), EPS);
    assertEquals(0.2, DashboardControls.getFlywheelScale(), EPS);

    selectModeDisabled(DashboardControls.MODE_MATCH);
    assertEquals(1.0, DashboardControls.getDriveScale(), EPS);
    assertEquals(1.0, DashboardControls.getTurnScale(), EPS);
    assertEquals(1.0, DashboardControls.getFlywheelScale(), EPS);

    // Switching back to Demo restores the exact dashboard limits.
    selectModeDisabled(DashboardControls.MODE_DEMO);
    assertEquals(0.25, DashboardControls.getDriveScale(), EPS);
    assertEquals(0.2, DashboardControls.getFlywheelScale(), EPS);
  }

  @Test
  void ledShowsMatchRedWhenBlockedAndRestoresSavedThemeInDemo() {
    String savedTheme = LEDPattern.MARIGOLD_BRIDGE.getDashboardName();
    selectLedPattern(savedTheme);
    settle(6);
    assertTrue(anyPixelLit(), "Demo mode should render LED theme");
    assertNotEquals("Off", SmartDashboard.getString("LED Effective State", ""));

    selectModeDisabled(DashboardControls.MODE_MATCH);
    settle(4);
    assertTrue(allPixelsAre(255, 0, 0), "Match mode while disabled must show solid red");
    assertTrue(allOnboardPixelsAre(255, 0, 0), "CANdle onboard LEDs must show solid red too");
    assertEquals("Red", SmartDashboard.getString("LED Effective State", ""));
    assertEquals(
        MatchShotReadiness.REASON_DISABLED,
        SmartDashboard.getString("LED Shot Blocked Reason", ""));

    // Saved theme selection was not overwritten, so Demo restores it on switch back.
    assertEquals(savedTheme, NT.getEntry(LED.PATTERN_SETTING_KEY + "/selected").getString(""));
    selectModeDisabled(DashboardControls.MODE_DEMO);
    settle(4);
    assertTrue(anyPixelLit(), "Demo mode should restore LED lighting after returning from Match");
    assertFalse(allPixelsAre(255, 0, 0), "Demo theme render should replace Match red");
  }

  @Test
  void ledMatchGreenShowsScoringAndFerryZonesWithDebounce() {
    selectModeDisabled(DashboardControls.MODE_MATCH);
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    DriverStationSim.notifyNewData();
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();

    double hubX = Constants.FieldConstants.BLUE_HUB_LOCATION.getX();
    double hubY = Constants.FieldConstants.BLUE_HUB_LOCATION.getY();
    Pose2d shotPose = new Pose2d(hubX - 3.05, hubY, Rotation2d.kZero);

    try {
      // Flywheel stays OFF: scoring zone alone must turn LED green once debounce passes.
      Drive.mInstance.setPose(shotPose);
      settle(20); // 0.4 s > 0.25 s debounce

      assertTrue(allPixelsAre(0, 255, 0), "in scoring zone must be green even with drum off");
      assertTrue(allOnboardPixelsAre(0, 255, 0));
      assertEquals("Green", SmartDashboard.getString("LED Effective State", ""));
      assertEquals("", SmartDashboard.getString("LED Shot Blocked Reason", ""));
      assertTrue(SmartDashboard.getBoolean("LED Shot Ready", false));

      // Brief 0.06 s excursion outside zone must NOT flip LED back to red (debounce stops chatter).
      Drive.mInstance.setPose(new Pose2d(14.5, 4.0, Rotation2d.kZero));
      settle(3);
      Drive.mInstance.setPose(shotPose);
      settle(3);
      assertTrue(allPixelsAre(0, 255, 0), "brief boundary excursion must be debounced");

      // Stay out of all valid zones (far from HUB and ferry target out of range) -> steady red.
      Drive.mInstance.setPose(new Pose2d(14.5, 4.0, Rotation2d.kZero));
      settle(20);
      assertTrue(allPixelsAre(255, 0, 0), "outside all shot/ferry ranges must be red");
      assertEquals("Red", SmartDashboard.getString("LED Effective State", ""));
      assertEquals(
          MatchShotReadiness.REASON_FERRY_OUT_OF_RANGE,
          SmartDashboard.getString("LED Shot Blocked Reason", ""));

      // Ferry pass zone in neutral zone (within range of alliance landing target) -> green.
      Pose2d ferryPose = null;
      for (double x = 5.5; x <= 9.0; x += 0.1) {
        Pose2d cand = new Pose2d(x, 5.5, Rotation2d.kZero);
        if (MatchShotReadiness.evaluate(true, false, cand, 0.0, 0.0, 0.0).ferryAllowed()) {
          ferryPose = cand;
          break;
        }
      }
      assertNotNull(ferryPose, "expected a ferry-capable pose in neutral zone");
      Drive.mInstance.setPose(ferryPose);
      settle(20);
      assertTrue(allPixelsAre(0, 255, 0), "ferry pass zone must be green too");
    } finally {
      Drive.mInstance.setPose(new Pose2d(3.0, 4.0, Rotation2d.kZero));
      settle(20);
      SCHEDULER.cancelAll();
      settle(2);
    }
  }

  private static String innerDeferredCommandName() throws Exception {
    Command outer = SCHEDULER.requiring(Drum.mInstance);
    assertNotNull(outer, "RT must schedule a command requiring Drum");
    assertEquals(
        "edu.wpi.first.wpilibj2.command.DeferredCommand",
        outer.getClass().getName(),
        "Match RT shootOrFerryCommand is wrapped in Commands.defer");
    java.lang.reflect.Field f = outer.getClass().getDeclaredField("m_command");
    f.setAccessible(true);
    Command inner = (Command) f.get(outer);
    assertNotNull(inner);
    return inner.getClass().getName();
  }

  @Test
  void rightTriggerHasNoDeadZoneBetweenHubAndAllianceZoneLine() throws Exception {
    selectModeDisabled(DashboardControls.MODE_MATCH);
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    DriverStationSim.notifyNewData();
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();

    double hubX = Constants.FieldConstants.BLUE_HUB_LOCATION.getX();
    double hubY = Constants.FieldConstants.BLUE_HUB_LOCATION.getY();

    try {
      // Between old HUB-center boundary (4.623) and alliance-zone line (5.185) used to run INACTIVE
      // Ferry.
      Drive.mInstance.stop();
      settle(5);
      Drive.mInstance.setPose(new Pose2d(hubX + 0.2, hubY, Rotation2d.kZero));
      pressRightTrigger();
      settle(2);
      assertEquals(
          "frc.robot.commands.match.ShootingCommand.Shooting",
          innerDeferredCommandName(),
          "inside alliance zone must run HUB Shooting, not inactive Ferry: pose="
              + Drive.mInstance.getPose()
              + " alliance="
              + edu.wpi.first.wpilibj.DriverStation.getAlliance()
              + " inZone="
              + FieldLayout.isPoseWithinAllianceZone(false, Drive.mInstance.getPose()));
      releaseRightTrigger();
      settle(3);

      // Outside alliance zone runs Ferry (which has an active target there).
      Drive.mInstance.stop();
      settle(5);
      Drive.mInstance.setPose(new Pose2d(6.0, hubY, Rotation2d.kZero));
      pressRightTrigger();
      settle(2);
      assertEquals("frc.robot.commands.match.FerryCommand.Ferry", innerDeferredCommandName());
      releaseRightTrigger();
      settle(3);
    } finally {
      releaseRightTrigger();
      SCHEDULER.cancelAll();
      settle(2);
    }
  }

  @Test
  void modeSwitchFromElasticIsBlockedWhileEnabledAndAllowedWhileDisabled() {
    assertTrue(DashboardControls.isDemoMode());
    // Enabled -> attempt to switch to Match must be rejected and chooser reverted.
    writeModeSelected(DashboardControls.MODE_MATCH);
    assertTrue(DashboardControls.isDemoMode(), "mode must not switch while Enabled");
    assertEquals(
        DashboardControls.MODE_DEMO,
        NT.getEntry(RobotContainer.MODE_CHOOSER_TOPIC + "/selected").getString(""));
    assertTrue(SmartDashboard.getString("Robot Mode Status", "").contains("Disabled"));

    // Now disable and request Match -> switches.
    selectModeDisabled(DashboardControls.MODE_MATCH);
    assertTrue(DashboardControls.isMatchMode());
  }

  @Test
  void shootingManualAndIntakeUseMainPositionsWithModeImplementations() {
    // Demo: A -> demo Shooting, X -> demo Manual, LT -> demo IntakeCommand.
    press(BUTTON_A);
    assertNotNull(SCHEDULER.requiring(Drum.mInstance));
    assertEquals(
        "frc.robot.commands.ShootingCommand.Shooting",
        SCHEDULER.requiring(Drum.mInstance).getClass().getName());
    release(BUTTON_A);

    press(BUTTON_X);
    assertEquals(
        "frc.robot.commands.ManualCommand.Manual",
        SCHEDULER.requiring(Drum.mInstance).getClass().getName());
    release(BUTTON_X);

    DriverStationSim.setJoystickAxis(PORT, AXIS_LEFT_TRIGGER, 0.6);
    settle(3);
    assertEquals(
        "frc.robot.commands.IntakeCommand.IntakeCommand",
        SCHEDULER.requiring(IntakeRoller.mInstance).getClass().getName());
    DriverStationSim.setJoystickAxis(PORT, AXIS_LEFT_TRIGGER, 0.0);
    settle(5);
    assertNull(SCHEDULER.requiring(IntakeRoller.mInstance));

    // Demo RB schedules demo Shooting while leaving Drive to the default command so operator can
    // steer.
    Command driveDefaultBefore = Drive.mInstance.getDefaultCommand();
    press(BUTTON_RB);
    assertNotNull(SCHEDULER.requiring(Drum.mInstance));
    assertEquals(
        "frc.robot.commands.ShootingCommand.Shooting",
        SCHEDULER.requiring(Drum.mInstance).getClass().getName());
    assertEquals(driveDefaultBefore, Drive.mInstance.getDefaultCommand());
    release(BUTTON_RB);

    // Match: X -> match energy-save Shooting(true), A unbound, LT -> match IntakeCommand.
    selectModeDisabled(DashboardControls.MODE_MATCH);
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    Pose2d matchPose = new Pose2d(3.0, 4.0, Rotation2d.kZero);
    Drive.mInstance.setPose(matchPose);
    settle(6);

    press(BUTTON_X);
    assertNotNull(SCHEDULER.requiring(Drum.mInstance));
    assertEquals(
        "frc.robot.commands.match.ShootingCommand.Shooting",
        SCHEDULER.requiring(Drum.mInstance).getClass().getName());
    Drum.mInstance.periodic();
    double hubDistance =
        Drive.mInstance
            .getPose()
            .getTranslation()
            .getDistance(Constants.FieldConstants.BLUE_HUB_LOCATION);
    double expectedEnergySaveRotps =
        ShootingConstants.distanceToShooterRotps.get(hubDistance)
            * ShootingConstants.kSpeed.getAsDouble()
            * 1.008;
    assertEquals(
        expectedEnergySaveRotps,
        Drum.mInstance.getVelocitySetpointRotPerSec(),
        EPS,
        "Match X must run energy-save Shooting(true) with the 1.008 flywheel factor");
    release(BUTTON_X);

    press(BUTTON_A);
    assertNull(
        SCHEDULER.requiring(Drum.mInstance), "Match A must be unbound and not start shooting");
    release(BUTTON_A);

    DriverStationSim.setJoystickAxis(PORT, AXIS_LEFT_TRIGGER, 0.6);
    settle(3);
    assertEquals(
        "frc.robot.commands.match.IntakeCommand.IntakeCommand",
        SCHEDULER.requiring(IntakeRoller.mInstance).getClass().getName());
    DriverStationSim.setJoystickAxis(PORT, AXIS_LEFT_TRIGGER, 0.0);
    settle(5);

    // Match RB is unbound: does not start shooting or interrupt default drive.
    press(BUTTON_RB);
    assertSame(Drive.mInstance.getDefaultCommand(), SCHEDULER.requiring(Drive.mInstance));
    assertNull(SCHEDULER.requiring(Drum.mInstance), "Match RB must not start shooting");
    release(BUTTON_RB);
  }

  @Test
  void rightTriggerEjectsInDemoAndAutoAimShootsInMatch() {
    // Demo: RT reverses Indexer + Feeder at -3V without scheduling a shooting command.
    pressRightTrigger();
    assertEquals(-3.0, Indexer.mInstance.getVoltageSetpoint(), EPS);
    assertEquals(-3.0, Feeder.mInstance.getVoltageSetpoint(), EPS);
    assertNull(SCHEDULER.requiring(Drum.mInstance), "Demo RT reverse must not start shooting");
    releaseRightTrigger();
    assertEquals(0.0, Indexer.mInstance.getVoltageSetpoint(), EPS);
    assertEquals(0.0, Feeder.mInstance.getVoltageSetpoint(), EPS);

    // Match: RT on the Blue HUB alliance side runs auto-aim Shooting via shootOrFerry defer.
    selectModeDisabled(DashboardControls.MODE_MATCH);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    Drive.mInstance.setPose(new Pose2d(3.0, 4.0, Rotation2d.kZero));
    settle(6);

    pressRightTrigger();
    Command matchShootCmd = SCHEDULER.requiring(Drum.mInstance);
    assertNotNull(matchShootCmd, "Match RT in alliance area should schedule shooting");
    assertSame(matchShootCmd, SCHEDULER.requiring(Drive.mInstance));
    assertSame(matchShootCmd, SCHEDULER.requiring(Indexer.mInstance));
    assertSame(matchShootCmd, SCHEDULER.requiring(Feeder.mInstance));
    assertNotSame(Drive.mInstance.getDefaultCommand(), matchShootCmd);
    assertEquals(0.0, Indexer.mInstance.getVoltageSetpoint(), EPS);
    assertEquals(0.0, Feeder.mInstance.getVoltageSetpoint(), EPS);

    releaseRightTrigger();
    assertSame(Drive.mInstance.getDefaultCommand(), SCHEDULER.requiring(Drive.mInstance));
    assertEquals(0.0, Indexer.mInstance.getVoltageSetpoint(), EPS);
    assertEquals(0.0, Feeder.mInstance.getVoltageSetpoint(), EPS);

    // Match: RT outside the HUB alliance side runs Ferry auto-aim rather than reverse eject.
    Drive.mInstance.setPose(new Pose2d(6.0, 4.0, Rotation2d.kZero));
    settle(3);
    pressRightTrigger();
    Command ferryCmd = SCHEDULER.requiring(Drum.mInstance);
    assertNotNull(ferryCmd, "Match RT outside HUB alliance area should schedule Ferry");
    assertSame(ferryCmd, SCHEDULER.requiring(Drive.mInstance));
    assertNotSame(Drive.mInstance.getDefaultCommand(), ferryCmd);
    assertEquals(0.0, Indexer.mInstance.getVoltageSetpoint(), EPS);
    releaseRightTrigger();
    assertSame(Drive.mInstance.getDefaultCommand(), SCHEDULER.requiring(Drive.mInstance));
    assertEquals(0.0, Indexer.mInstance.getVoltageSetpoint(), EPS);
  }

  @Test
  void matchShootingHighStatorCurrentTriggersUnjamBackOff() {
    selectModeDisabled(DashboardControls.MODE_MATCH);
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();

    double hubX = Constants.FieldConstants.BLUE_HUB_LOCATION.getX();
    double hubY = Constants.FieldConstants.BLUE_HUB_LOCATION.getY();
    Drive.mInstance.setPose(new Pose2d(hubX - 2.5, hubY, Rotation2d.kZero));
    settle(5);

    try {
      pressRightTrigger();
      // Wait until Shooting leaves AIM and drives the feeder at velocity.
      boolean feeding = false;
      for (int i = 0; i < 300; i++) {
        settle(1);
        if (Feeder.mInstance.getVelocitySetpointRotPerSec() > 40.0) {
          feeding = true;
          break;
        }
      }
      assertTrue(feeding, "Match Shooting must reach velocity feeding before jam test");
      // Feeding must run forward cleanly without false UNJAM before any fault is injected.
      settle(60); // 1.2 s of healthy simulated feed
      assertTrue(
          Feeder.mInstance.getVelocitySetpointRotPerSec() > 40.0,
          "healthy feed must not false-trigger UNJAM after entering SHOOT");

      // Force both leader/follower stator currents above new 70 A threshold (80 A > 70 A).
      Indexer.mInstance.setStatorCurrentAmpsOverrideForTest(80.0);
      Feeder.mInstance.setStatorCurrentAmpsOverrideForTest(80.0);
      settle(22); // 0.44 s > 0.3 s current jam debounce

      assertEquals(
          -ShootingConstants.UNJAM_Feeder_Current.getAsDouble(),
          Feeder.mInstance.getVoltageSetpoint(),
          0.05,
          "current jam must enter UNJAM and run feeder reverse voltage");
      assertTrue(
          Indexer.mInstance.getVelocitySetpointRotPerSec()
              < -ShootingConstants.UNJAM_INDEXER_Current.getAsDouble() + 1.0,
          "UNJAM must command negative indexer velocity");
    } finally {
      Indexer.mInstance.setStatorCurrentAmpsOverrideForTest(null);
      Feeder.mInstance.setStatorCurrentAmpsOverrideForTest(null);
      releaseRightTrigger();
      SCHEDULER.cancelAll();
      settle(2);
    }
  }

  @Test
  void ledBackAndStartButtonsOnlyWorkInDemoMode() {
    String initialPattern = NT.getEntry(LED.PATTERN_SETTING_KEY + "/selected").getString("");
    String initialEffect = NT.getEntry(LED.EFFECT_SETTING_KEY + "/selected").getString("");

    press(BUTTON_BACK);
    String patternAfterBack = NT.getEntry(LED.PATTERN_SETTING_KEY + "/selected").getString("");
    assertNotEquals(initialPattern, patternAfterBack, "Back should cycle LED theme in Demo");

    press(BUTTON_START);
    String effectAfterStart = NT.getEntry(LED.EFFECT_SETTING_KEY + "/selected").getString("");
    assertNotEquals(initialEffect, effectAfterStart, "Start should cycle LED idle effect in Demo");

    selectModeDisabled(DashboardControls.MODE_MATCH);
    String patternInMatch = NT.getEntry(LED.PATTERN_SETTING_KEY + "/selected").getString("");
    String effectInMatch = NT.getEntry(LED.EFFECT_SETTING_KEY + "/selected").getString("");

    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    press(BUTTON_BACK);
    press(BUTTON_START);
    assertEquals(
        patternInMatch,
        NT.getEntry(LED.PATTERN_SETTING_KEY + "/selected").getString(""),
        "Back must not change LED theme in Match mode");
    assertEquals(
        effectInMatch,
        NT.getEntry(LED.EFFECT_SETTING_KEY + "/selected").getString(""),
        "Start must not change LED effect in Match mode");
  }

  @Test
  void headingResetAndZeroingBindingsMatchMainLayout() {
    // B resets heading to 0 on Blue while Disabled (ignoringDisable=true), position kept.
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    Drive.mInstance.setPose(new Pose2d(2.5, 3.2, Rotation2d.fromDegrees(60)));
    settle(2);
    press(BUTTON_B);
    assertEquals(2.5, Drive.mInstance.getPose().getX(), 0.05);
    assertEquals(3.2, Drive.mInstance.getPose().getY(), 0.05);
    assertEquals(0.0, Drive.mInstance.getPose().getRotation().getRadians(), 0.02);

    // Y schedules Hood homing group; D-pad Left schedules intake-inward homing (Enabled only).
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    settle(3);
    press(BUTTON_Y);
    assertNotNull(SCHEDULER.requiring(Hood.mInstance), "Y should start homing command on Hood");
    SCHEDULER.cancelAll();
    settle(2);

    DriverStationSim.setJoystickPOV(PORT, 0, 270); // D-pad Left
    settle(3);
    assertNotNull(
        SCHEDULER.requiring(IntakeDeploy.mInstance),
        "D-pad Left should start intake deploy homing");
    DriverStationSim.setJoystickPOV(PORT, 0, -1);
    SCHEDULER.cancelAll();
  }

  @Test
  void drivePoseUsesStandardShooterPlusXWithout180Offset() {
    Drive.mInstance.setPose(new Pose2d(3.0, 4.0, Rotation2d.fromDegrees(40.0)));
    assertEquals(40.0, Drive.mInstance.getPose().getRotation().getDegrees(), 1e-4);
  }

  @Test
  void visionConversionAndStepLimiterPreventViolentTagReacquisitionJumps() {
    Pose2d converted =
        Vision.toShooterFramePose(new Pose2d(5.0, 4.0, Rotation2d.fromDegrees(-20.0)));
    assertEquals(5.0, converted.getX(), 1e-9);
    assertEquals(4.0, converted.getY(), 1e-9);
    assertEquals(160.0, converted.getRotation().getDegrees(), 1e-6);

    Drive.mInstance.setPose(new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(10.0)));
    settle(1);
    Pose2d target = new Pose2d(5.0, 3.0, Rotation2d.fromDegrees(100.0));
    double startX = Drive.mInstance.getPose().getX();
    double startDeg = Drive.mInstance.getPose().getRotation().getDegrees();

    // One periodic step toward a far target must be strictly bounded, never a teleport.
    Drive.mInstance.setVisionCorrectionTarget(target, true);
    settle(1);
    assertEquals(
        0.04,
        Math.hypot(
            Drive.mInstance.getPose().getX() - startX, Drive.mInstance.getPose().getY() - 3.0),
        1e-4,
        "single loop vision correction must not move more than max step");
    assertTrue(Drive.mInstance.getPose().getX() > startX, "correction must move toward target");
    assertTrue(
        Math.abs(Drive.mInstance.getPose().getRotation().getDegrees() - startDeg) <= 1.2 + 1e-4,
        "single loop heading correction must be rate limited");

    // Keep refreshing with the latest vision target (like new Limelight frames arriving).
    for (int i = 0; i < 200; i++) {
      Drive.mInstance.setVisionCorrectionTarget(target, true);
      settle(1);
    }
    assertEquals(target.getX(), Drive.mInstance.getPose().getX(), 1e-3, "correction must converge");
    assertEquals(target.getY(), Drive.mInstance.getPose().getY(), 1e-3);
    assertEquals(
        0.0,
        MathUtil.angleModulus(
            Drive.mInstance.getPose().getRotation().getRadians()
                - target.getRotation().getRadians()),
        Math.toRadians(1.0));
    assertFalse(Drive.mInstance.isVisionConverging(), "converged pose is no longer converging");
  }

  @Test
  void firstValidVisionEstimateSeedsPositionAndHeadingAfterRestart() {
    String camName = "limelight_seed_test";
    Vision testVision = new Vision(camName);
    testVision.enable();

    Drive.mInstance.setPose(new Pose2d(0.2, 0.3, Rotation2d.kZero));
    settle(2);

    double[] botpose = new double[11 + 7 * 2];
    botpose[0] = 5.5; // x meters
    botpose[1] = 3.2; // y meters
    botpose[5] = 30.0; // yaw deg
    botpose[6] = 10.0; // latency ms
    botpose[7] = 2.0; // tagCount
    botpose[9] = 2.0; // avgTagDist
    NT.getEntry("/" + camName + "/botpose_wpiblue").setDoubleArray(botpose);
    NT.getEntry("/" + camName + "/ta").setDouble(0.2);
    SmartDashboard.updateValues();
    NT.flush();

    testVision.periodic();

    Pose2d pose = Drive.mInstance.getPose();
    assertEquals(5.5, pose.getX(), 0.05, "first valid vision must snap X to camera pose");
    assertEquals(3.2, pose.getY(), 0.05, "first valid vision must snap Y to camera pose");
    double expectedHeadingRad = Math.toRadians(30.0 + 180.0);
    assertEquals(
        0.0,
        Math.abs(MathUtil.angleModulus(pose.getRotation().getRadians() - expectedHeadingRad)),
        Math.toRadians(1.0),
        "first valid vision must snap shooter heading");
  }

  @Test
  void blueFieldRelativeDriveFollowsFieldAxesAtNonZeroIntakeHeading() {
    selectModeDisabled(DashboardControls.MODE_MATCH);
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    DriverStationSim.notifyNewData();
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();

    Drive.mInstance.setPose(new Pose2d(3.0, 4.0, Rotation2d.fromDegrees(60)));
    settle(2);
    assertEquals(60.0, Drive.mInstance.getPose().getRotation().getDegrees(), 2.0);

    double x0 = Drive.mInstance.getPose().getX();
    double y0 = Drive.mInstance.getPose().getY();
    DriverStationSim.setJoystickAxis(PORT, 1, -0.8);
    settle(45);
    DriverStationSim.setJoystickAxis(PORT, 1, 0.0);
    settle(10);
    assertTrue(
        Drive.mInstance.getPose().getX() > x0 + 0.2,
        "Blue push-forward must move along field +X even when intake heading is 60 deg");
    assertEquals(y0, Drive.mInstance.getPose().getY(), 0.3);

    Drive.mInstance.setPose(new Pose2d(3.0, 4.0, Rotation2d.fromDegrees(-70)));
    settle(2);
    double x1 = Drive.mInstance.getPose().getX();
    double y1 = Drive.mInstance.getPose().getY();
    DriverStationSim.setJoystickAxis(PORT, 0, -0.8);
    settle(45);
    DriverStationSim.setJoystickAxis(PORT, 0, 0.0);
    settle(10);
    assertTrue(
        Drive.mInstance.getPose().getY() > y1 + 0.2,
        "Blue push-left must move along field +Y even when intake heading is -70 deg");
    assertEquals(x1, Drive.mInstance.getPose().getX(), 0.3);
  }

  @Test
  void matchAutoAimTurnsIntakeHeadingTowardBlueHubNotAway() {
    selectModeDisabled(DashboardControls.MODE_MATCH);
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    DriverStationSim.notifyNewData();
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();

    double hubX = Constants.FieldConstants.BLUE_HUB_LOCATION.getX();
    double hubY = Constants.FieldConstants.BLUE_HUB_LOCATION.getY();
    Drive.mInstance.setPose(new Pose2d(hubX - 3.0, hubY, Rotation2d.kPi));
    settle(5);

    pressRightTrigger();
    settle(150);
    releaseRightTrigger();

    Pose2d endPose = Drive.mInstance.getPose();
    double targetRad = Math.atan2(hubY - endPose.getY(), hubX - endPose.getX());
    double currentRad = endPose.getRotation().getRadians();
    double errToHub = Math.abs(edu.wpi.first.math.MathUtil.angleModulus(currentRad - targetRad));
    double errOpposite =
        Math.abs(edu.wpi.first.math.MathUtil.angleModulus(currentRad - targetRad + Math.PI));
    assertTrue(
        errToHub < 0.35 && errToHub < errOpposite,
        "Holding RT on Blue HUB side must aim toward HUB: currentDeg="
            + Math.toDegrees(currentRad)
            + " targetDeg="
            + Math.toDegrees(targetRad));
  }

  @Test
  void matchAutonomousAndMatchTimeAreExposed() {
    assertNull(container.getAutonomousCommand(), "Demo mode has no autonomous command");

    selectModeDisabled(DashboardControls.MODE_MATCH);
    assertNotNull(container.getAutonomousCommand(), "Match mode uses Auto Choices auto");

    container.updateDashboardOutputs();
    SmartDashboard.updateValues();
    NT.flush();
    double matchTime = NT.getEntry("/SmartDashboard/Match Time").getDouble(Double.NaN);
    assertFalse(Double.isNaN(matchTime), "Match Time (s) must be published for Elastic");
    assertTrue(NT.getEntry("/SmartDashboard/Match Phase").getString("").length() > 0);
  }

  private static AddressableLEDBuffer ledBuffer(String fieldName) {
    try {
      Field field = LED.class.getDeclaredField(fieldName);
      field.setAccessible(true);
      return (AddressableLEDBuffer) field.get(LED.mInstance);
    } catch (ReflectiveOperationException e) {
      throw new IllegalStateException(e);
    }
  }

  private static boolean allPixelsAre(int r, int g, int b) {
    AddressableLEDBuffer buffer = ledBuffer("buffer");
    for (int i = 0; i < buffer.getLength(); i++) {
      if (buffer.getRed(i) != r || buffer.getGreen(i) != g || buffer.getBlue(i) != b) {
        return false;
      }
    }
    return true;
  }

  private static boolean allOnboardPixelsAre(int r, int g, int b) {
    AddressableLEDBuffer buffer = ledBuffer("onboardBuffer");
    for (int i = 0; i < buffer.getLength(); i++) {
      if (buffer.getRed(i) != r || buffer.getGreen(i) != g || buffer.getBlue(i) != b) {
        return false;
      }
    }
    return true;
  }

  private static boolean anyPixelLit() {
    AddressableLEDBuffer buffer = ledBuffer("buffer");
    for (int i = 0; i < buffer.getLength(); i++) {
      if (buffer.getRed(i) != 0 || buffer.getGreen(i) != 0 || buffer.getBlue(i) != 0) {
        return true;
      }
    }
    return false;
  }
}
