// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.lib.rebuilt.ShiftUtil;
import frc.robot.simulation.FuelSimulation;
import frc.robot.simulation.MapleSimArena;
import frc.robot.subsystems.Drum.Drum;
import frc.robot.subsystems.Feeder.Feeder;
import frc.robot.subsystems.Indexer.Indexer;
import frc.robot.subsystems.IntakeRoller.IntakeRoller;
import frc.robot.util.DashboardControls;
import frc.robot.util.OperatorStatus;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

/**
 * The VM is configured to automatically run this class, and to call the functions corresponding to
 * each mode, as described in the TimedRobot documentation. If you change the name of this class or
 * the package after creating this project, you must also update the build.gradle file in the
 * project.
 */
public class Robot extends LoggedRobot {
  private Command autonomousCommand;
  private RobotContainer robotContainer;
  private int dashboardPublishCounter = 0;

  public Robot() {
    Logger.recordMetadata("ProjectName", BuildConstants.MAVEN_NAME);
    Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
    Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
    Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
    Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);
    Logger.recordMetadata(
        "GitDirty",
        switch (BuildConstants.DIRTY) {
          case 0 -> "All changes committed";
          case 1 -> "Uncommitted changes";
          default -> "Unknown";
        });

    switch (Constants.currentMode) {
      case REAL:
        Logger.addDataReceiver(new WPILOGWriter());
        Logger.addDataReceiver(new NT4Publisher());
        break;

      case SIM:
        Logger.addDataReceiver(new NT4Publisher());
        break;

      case REPLAY:
        setUseTiming(false);
        String logPath = LogFileUtil.findReplayLog();
        Logger.setReplaySource(new WPILOGReader(logPath));
        Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
        break;
    }

    Logger.start();

    // Restore saved Elastic settings (including Demo/Match mode and LED choices) before building
    // the container so subsystems, choosers and default commands start in the saved mode.
    DashboardControls.applySavedSettings();
    robotContainer = new RobotContainer();
  }

  /** This function is called periodically during all modes. */
  @Override
  public void robotPeriodic() {
    // Poll Elastic mode selection before button/scheduler polling; mode switches are only applied
    // while Disabled and cancel stale commands before new-mode triggers are evaluated.
    robotContainer.pollRobotMode();

    CommandScheduler.getInstance().run();

    OperatorStatus.update();

    // Dashboard data only needs human-display frequency (10 Hz), avoiding NT serialization spikes.
    if (++dashboardPublishCounter >= 5) {
      dashboardPublishCounter = 0;
      robotContainer.updateDashboardOutputs();
      OperatorStatus.publish(RobotContainer.CONTROLLER_PORT);
      ShiftUtil.publishShiftInfo();
    }

    ShiftUtil.ShiftInfo shiftInfo = ShiftUtil.getOfficialShiftInfo();
    Logger.recordOutput("Shift/CurrentShift", shiftInfo.currentShift());
    Logger.recordOutput("Shift/Active", shiftInfo.active());
    Logger.recordOutput("Shift/ElapsedTime", shiftInfo.elapsedTime());
    Logger.recordOutput("Shift/RemainingTime", shiftInfo.remainingTime());

    DashboardControls.logEffectiveValues();
    DashboardControls.persistIfChanged();
  }

  /** This function is called once when the robot is disabled. */
  @Override
  public void disabledInit() {
    // Never re-enable into a standing shooter or reverse-eject request.
    Drum.mInstance.stop();
    Indexer.mInstance.setV(0);
    Feeder.mInstance.setV(0);
    IntakeRoller.mInstance.setV(0);
  }

  /** This function is called periodically when disabled. */
  @Override
  public void disabledPeriodic() {}

  /** Schedules the selected Match autonomous in Match mode; Demo mode has no autonomous command. */
  @Override
  public void autonomousInit() {
    autonomousCommand = robotContainer.getAutonomousCommand();
    if (autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(autonomousCommand);
    }
  }

  /** This function is called periodically during autonomous. */
  @Override
  public void autonomousPeriodic() {}

  /** This function is called once when teleop is enabled. */
  @Override
  public void teleopInit() {
    if (autonomousCommand != null) {
      autonomousCommand.cancel();
    }
    ShiftUtil.initialize();
  }

  /** This function is called periodically during operator control. */
  @Override
  public void teleopPeriodic() {}

  /** This function is called once when test mode is enabled. */
  @Override
  public void testInit() {
    CommandScheduler.getInstance().cancelAll();
  }

  /** This function is called periodically during test mode. */
  @Override
  public void testPeriodic() {}

  /** This function is called once when the robot is first started up. */
  @Override
  public void simulationInit() {
    if (Constants.currentMode == Constants.Mode.SIM) {
      MapleSimArena.getInstance().resetField();
    }
  }

  /** This function is called periodically whilst in simulation. */
  @Override
  public void simulationPeriodic() {
    if (Constants.currentMode == Constants.Mode.SIM) {
      MapleSimArena.getInstance().simulationPeriodic();
      FuelSimulation fuelSimulation = FuelSimulation.getInstance();
      if (fuelSimulation != null) {
        fuelSimulation.simulationPeriodic();
      }
    }
  }
}
