// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.pathfinding.Pathfinding;
import com.pathplanner.lib.util.PathPlannerLogging;
import edu.wpi.first.hal.FRCNetComm.tInstances;
import edu.wpi.first.hal.FRCNetComm.tResourceType;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants;
import frc.robot.Constants.Mode;
import frc.robot.FieldLayout;
import frc.robot.commands.match.FerryCommand.FerryConstants;
import frc.robot.generated.TunerConstants;
import frc.robot.simulation.MapleSimArena;
import frc.robot.util.DashboardControls;
import frc.robot.util.LocalADStarAK;
import java.util.ArrayList;
import java.util.Collections;
import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Drive extends SubsystemBase {
  public static Drive mInstance;

  // TunerConstants doesn't include these constants, so they are declared locally
  static final double ODOMETRY_FREQUENCY = TunerConstants.kCANBus.isNetworkFD() ? 250.0 : 100.0;
  public static final double DRIVE_BASE_RADIUS =
      Math.max(
          Math.max(
              Math.hypot(TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY),
              Math.hypot(TunerConstants.FrontRight.LocationX, TunerConstants.FrontRight.LocationY)),
          Math.max(
              Math.hypot(TunerConstants.BackLeft.LocationX, TunerConstants.BackLeft.LocationY),
              Math.hypot(TunerConstants.BackRight.LocationX, TunerConstants.BackRight.LocationY)));

  // PathPlanner config constants
  private static final double ROBOT_MASS_KG = 74.088;
  private static final double ROBOT_MOI = 6.883;
  private static final double WHEEL_COF = 1.2;
  private static final RobotConfig PP_CONFIG =
      new RobotConfig(
          ROBOT_MASS_KG,
          ROBOT_MOI,
          new ModuleConfig(
              TunerConstants.FrontLeft.WheelRadius,
              TunerConstants.kSpeedAt12Volts.in(MetersPerSecond),
              WHEEL_COF,
              DCMotor.getKrakenX60Foc(1)
                  .withReduction(TunerConstants.FrontLeft.DriveMotorGearRatio),
              TunerConstants.FrontLeft.SlipCurrent,
              1),
          getModuleTranslations());

  static final Lock odometryLock = new ReentrantLock();
  private final GyroIO gyroIO;
  private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();
  private final Module[] modules = new Module[4]; // FL, FR, BL, BR
  private final BaseStatusSignal[] statusSignals;
  private final SysIdRoutine sysId;
  private final Alert gyroDisconnectedAlert =
      new Alert("Disconnected gyro, using kinematics as fallback.", AlertType.kError);

  private SwerveDriveKinematics kinematics = new SwerveDriveKinematics(getModuleTranslations());
  private final StartupAlignGate startupAlignGate = new StartupAlignGate();
  private Rotation2d rawGyroRotation = Rotation2d.kZero;
  private SwerveModulePosition[] lastModulePositions = // For delta tracking
      new SwerveModulePosition[] {
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition()
      };
  private SwerveDrivePoseEstimator poseEstimator =
      new SwerveDrivePoseEstimator(kinematics, rawGyroRotation, lastModulePositions, Pose2d.kZero);
  private boolean startupHeadingInitialized = false;
  private boolean poseExplicitlySet = false;

  // Field2d sendable so dashboards (Elastic) can show the robot pose on a field widget;
  // AdvantageKit's Odometry/Robot output is a struct that Elastic's field widget can't read.
  private final Field2d dashboardField = new Field2d();
  private int dashboardPublishCounter = 0;

  public Drive(
      GyroIO gyroIO,
      ModuleIO flModuleIO,
      ModuleIO frModuleIO,
      ModuleIO blModuleIO,
      ModuleIO brModuleIO) {
    this.gyroIO = gyroIO;
    modules[0] = new Module(flModuleIO, 0, TunerConstants.FrontLeft);
    modules[1] = new Module(frModuleIO, 1, TunerConstants.FrontRight);
    modules[2] = new Module(blModuleIO, 2, TunerConstants.BackLeft);
    modules[3] = new Module(brModuleIO, 3, TunerConstants.BackRight);

    // Internal poseEstimator tracks the TunerConstants frame (heading = non-intake axis +X_T).
    // Public
    // pose/heading use the intake-forward frame, whose +X points opposite to X_T. Blue starts
    // assuming
    // intake faces field +X (0 deg) and Red assuming intake faces field -X (180 deg).
    if (Constants.currentMode == Mode.REAL && DriverStation.getAlliance().isPresent()) {
      applyStartupHeading(DriverStation.getAlliance().get() == Alliance.Red);
    }

    var statusSignalList = new ArrayList<BaseStatusSignal>();
    Collections.addAll(statusSignalList, gyroIO.getStatusSignals());
    for (var module : modules) {
      Collections.addAll(statusSignalList, module.getStatusSignals());
    }
    statusSignals = statusSignalList.toArray(BaseStatusSignal[]::new);

    // Usage reporting for swerve template
    HAL.report(tResourceType.kResourceType_RobotDrive, tInstances.kRobotDriveSwerve_AdvantageKit);

    // Start odometry thread
    PhoenixOdometryThread.getInstance().start();

    SmartDashboard.putData("Field", dashboardField);

    // Configure AutoBuilder for PathPlanner
    AutoBuilder.configure(
        this::getPose,
        this::setPose,
        this::getChassisSpeeds,
        (speeds) -> this.runVelocity(speeds),
        new PPHolonomicDriveController(
            // Translation was oscillating around the trajectory at kP=5.0. Lower proportional
            // correction plus light derivative damping produces a smoother response without
            // adding integral windup. Rotation already tracks closely, so leave it unchanged.
            new PIDConstants(10, 0.0, 0.2), new PIDConstants(5.0, 0.0, 0.0)),
        PP_CONFIG,
        () -> DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red,
        this);
    Pathfinding.setPathfinder(new LocalADStarAK());
    PathPlannerLogging.setLogActivePathCallback(
        (activePath) -> {
          Logger.recordOutput("Odometry/Trajectory", activePath.toArray(new Pose2d[0]));
        });
    PathPlannerLogging.setLogTargetPoseCallback(
        (targetPose) -> {
          Logger.recordOutput("Odometry/TrajectorySetpoint", targetPose);
        });

    // Configure SysId
    sysId =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                null,
                null,
                null,
                (state) -> Logger.recordOutput("Drive/SysIdState", state.toString())),
            new SysIdRoutine.Mechanism(
                (voltage) -> runCharacterization(voltage.in(Volts)), null, this));
  }

  @Override
  public void periodic() {
    odometryLock.lock(); // Prevents odometry updates while reading data
    try {
      // Phoenix documents a single bulk refresh as faster than refreshing signals separately.
      // Suppress DS error spam here; the per-device connection alerts below report failures.
      if (statusSignals.length > 0) {
        BaseStatusSignal.refreshAll(false, statusSignals);
      }
      gyroIO.updateInputs(gyroInputs);
      Logger.processInputs("Drive/Gyro", gyroInputs);
      for (var module : modules) {
        module.periodic();
      }
    } finally {
      odometryLock.unlock();
    }

    // Stop moving when disabled
    if (DriverStation.isDisabled()) {
      for (var module : modules) {
        module.stop();
      }
      startupAlignGate.reset();
    }

    // Log empty setpoint states when disabled
    if (DriverStation.isDisabled()) {
      Logger.recordOutput("SwerveStates/Setpoints", new SwerveModuleState[] {});
      Logger.recordOutput("SwerveStates/SetpointsOptimized", new SwerveModuleState[] {});
    }

    if (!startupHeadingInitialized
        && !poseExplicitlySet
        && Constants.currentMode == Mode.REAL
        && DriverStation.getAlliance().isPresent()) {
      applyStartupHeading(DriverStation.getAlliance().get() == Alliance.Red);
    }

    // Update odometry
    if (Constants.currentMode != Mode.SIM) {
      updateOdometry();
    }

    // Update gyro alert
    gyroDisconnectedAlert.set(!gyroInputs.connected && Constants.currentMode != Mode.SIM);

    Logger.recordOutput(
        "Odometry/DistanceToHub",
        getPose().getTranslation().getDistance(new Translation2d(11.9, 4.035)));

    Logger.recordOutput("Odometry/DistanceToFerryTarget", calculateFerryTargetDistance());

    // Field2d/NetworkTables serialization showed 20-40 ms spikes in the RIO trace. A 10 Hz field
    // display is visually smooth while leaving the 50 Hz control and AdvantageKit data untouched.
    if (++dashboardPublishCounter >= 5) {
      dashboardPublishCounter = 0;
      dashboardField.setRobotPose(getPose());
    }
  }

  private double calculateFerryTargetDistance() {
    Pose2d pose = getPose();
    boolean isRed =
        DriverStation.getAlliance().isPresent()
            && DriverStation.getAlliance().get() == Alliance.Red;

    if (FieldLayout.isPoseWithinAllianceZone(isRed, pose)) return 0.0;

    Translation2d target;
    if (FieldLayout.isPoseOnLeftSide(isRed, pose.getMeasureY())) {
      if (FieldLayout.distanceFromAllianceWall(pose.getMeasureX(), isRed)
          .lte(FieldLayout.FIELD_LENGTH.minus(Units.Feet.of(13)))) {
        target = FieldLayout.handleAllianceFlip(FerryConstants.kBlueLeftFerry, isRed);
      } else if (FieldLayout.distanceFromAllianceWall(pose.getMeasureX(), isRed)
          .lte(FieldLayout.FIELD_LENGTH.minus(Units.Feet.of(6.5)))) {
        target = FieldLayout.handleAllianceFlip(FerryConstants.kBlueLeftFarAllianceFerry, isRed);
      } else {
        target = FieldLayout.handleAllianceFlip(FerryConstants.kBlueLeftNeutralFerry, isRed);
      }
    } else {
      if (FieldLayout.distanceFromAllianceWall(pose.getMeasureX(), isRed)
          .lte(FieldLayout.FIELD_LENGTH.minus(Units.Feet.of(13)))) {
        target = FieldLayout.handleAllianceFlip(FerryConstants.kBlueRightFerry, isRed);
      } else if (FieldLayout.distanceFromAllianceWall(pose.getMeasureX(), isRed)
          .lte(FieldLayout.FIELD_LENGTH.minus(Units.Feet.of(6.5)))) {
        target = FieldLayout.handleAllianceFlip(FerryConstants.kBlueRightFarAllianceFerry, isRed);
      } else {
        target = FieldLayout.handleAllianceFlip(FerryConstants.kBlueRightNeutralFerry, isRed);
      }
    }
    Logger.recordOutput("Odometry/TargetPose", new Pose2d(target, Rotation2d.k180deg));
    return pose.getTranslation().getDistance(target);
  }

  /**
   * Runs the drive at the desired velocity.
   *
   * @param speeds Speeds in meters/sec
   */
  public void runVelocity(ChassisSpeeds speeds) {
    runVelocity(speeds, true);
  }

  /**
   * Runs the drive at the desired velocity. Dashboard drive/turn limits apply only in Demo mode;
   * the startup steer-alignment gate also runs only in Demo mode so Match driving stays identical
   * to the main competition code.
   */
  public void runVelocity(ChassisSpeeds speeds, boolean allowStartupAlign) {
    speeds = DashboardControls.applyDriveLimits(flipFrameSpeeds(speeds));

    // Calculate module setpoints
    ChassisSpeeds discreteSpeeds = ChassisSpeeds.discretize(speeds, 0.02);
    SwerveModuleState[] setpointStates = kinematics.toSwerveModuleStates(discreteSpeeds);
    SwerveDriveKinematics.desaturateWheelSpeeds(setpointStates, TunerConstants.kSpeedAt12Volts);

    boolean gateAllowed = allowStartupAlign && DashboardControls.isDemoMode();
    boolean translationCommanded =
        Math.abs(discreteSpeeds.vxMetersPerSecond) > 1e-6
            || Math.abs(discreteSpeeds.vyMetersPerSecond) > 1e-6;
    boolean allSteerAnglesAligned = true;
    for (int i = 0; i < 4; i++) {
      if (StartupAlignGate.optimizedSteerErrorRad(setpointStates[i].angle, modules[i].getAngle())
          > StartupAlignGate.ALIGN_TOLERANCE_RAD) {
        allSteerAnglesAligned = false;
        break;
      }
    }
    ChassisSpeeds measuredSpeeds = getChassisSpeeds();
    boolean measuredAtRest =
        Math.abs(measuredSpeeds.vxMetersPerSecond) < StartupAlignGate.REST_LINEAR_SPEED_MPS
            && Math.abs(measuredSpeeds.vyMetersPerSecond) < StartupAlignGate.REST_LINEAR_SPEED_MPS
            && Math.abs(measuredSpeeds.omegaRadiansPerSecond)
                < StartupAlignGate.REST_ANGULAR_SPEED_RADPS;
    boolean holdStartupDrive =
        startupAlignGate.shouldHoldDrive(
            Logger.getTimestamp() * 1e-6,
            translationCommanded,
            gateAllowed,
            measuredAtRest,
            allSteerAnglesAligned);
    Logger.recordOutput("Drive/StartupAlignHold", holdStartupDrive);
    if (holdStartupDrive) {
      for (int i = 0; i < 4; i++) {
        setpointStates[i].speedMetersPerSecond = 0.0;
      }
    }

    // Log unoptimized setpoints and setpoint speeds
    Logger.recordOutput("SwerveStates/Setpoints", setpointStates);
    Logger.recordOutput("SwerveChassisSpeeds/Setpoints", discreteSpeeds);

    // Send setpoints to modules
    for (int i = 0; i < 4; i++) {
      modules[i].runSetpoint(setpointStates[i]);
    }

    // Log optimized setpoints (runSetpoint mutates each state)
    Logger.recordOutput("SwerveStates/SetpointsOptimized", setpointStates);
  }

  /** Runs the drive in a straight line with the specified drive output. */
  public void runCharacterization(double output) {
    for (int i = 0; i < 4; i++) {
      modules[i].runCharacterization(output);
    }
  }

  /** Stops the drive. */
  public void stop() {
    runVelocity(new ChassisSpeeds());
  }

  /**
   * Runs the drive at the desired velocity, rotating around a custom center of rotation instead of
   * the robot center. Used for corner-pivot maneuvers.
   *
   * @param speeds Desired chassis speeds (typically only omega is nonzero)
   * @param centerOfRotation Center of rotation in robot frame (meters)
   */
  public void runVelocityWithCenterOfRotation(
      ChassisSpeeds speeds, Translation2d centerOfRotation) {
    speeds = DashboardControls.applyDriveLimits(flipFrameSpeeds(speeds));
    centerOfRotation = new Translation2d(-centerOfRotation.getX(), -centerOfRotation.getY());
    ChassisSpeeds discreteSpeeds = ChassisSpeeds.discretize(speeds, 0.02);
    SwerveModuleState[] setpointStates =
        kinematics.toSwerveModuleStates(discreteSpeeds, centerOfRotation);
    SwerveDriveKinematics.desaturateWheelSpeeds(setpointStates, TunerConstants.kSpeedAt12Volts);

    Logger.recordOutput("SwerveStates/Setpoints", setpointStates);
    Logger.recordOutput("SwerveChassisSpeeds/Setpoints", discreteSpeeds);

    for (int i = 0; i < 4; i++) {
      modules[i].runSetpoint(setpointStates[i]);
    }

    Logger.recordOutput("SwerveStates/SetpointsOptimized", setpointStates);
  }

  /**
   * Stops the drive and turns the modules to an X arrangement to resist movement. The modules will
   * return to their normal orientations the next time a nonzero velocity is requested.
   */
  public void stopWithX() {
    Rotation2d[] headings = new Rotation2d[4];
    for (int i = 0; i < 4; i++) {
      headings[i] = getModuleTranslations()[i].getAngle();
    }
    kinematics.resetHeadings(headings);
    stop();
  }

  /** Returns a command to run a quasistatic test in the specified direction. */
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return run(() -> runCharacterization(0.0))
        .withTimeout(1.0)
        .andThen(sysId.quasistatic(direction));
  }

  /** Returns a command to run a dynamic test in the specified direction. */
  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return run(() -> runCharacterization(0.0)).withTimeout(1.0).andThen(sysId.dynamic(direction));
  }

  /** Returns the module states (turn angles and drive velocities) for all of the modules. */
  @AutoLogOutput(key = "SwerveStates/Measured")
  private SwerveModuleState[] getModuleStates() {
    SwerveModuleState[] states = new SwerveModuleState[4];
    for (int i = 0; i < 4; i++) {
      states[i] = modules[i].getState();
    }
    return states;
  }

  /** Returns the module positions (turn angles and drive positions) for all of the modules. */
  private SwerveModulePosition[] getModulePositions() {
    SwerveModulePosition[] states = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      states[i] = modules[i].getPosition();
    }
    return states;
  }

  /** Returns the measured chassis speeds of the robot. */
  @AutoLogOutput(key = "SwerveChassisSpeeds/Measured")
  public ChassisSpeeds getChassisSpeeds() {
    return flipFrameSpeeds(kinematics.toChassisSpeeds(getModuleStates()));
  }

  /** Returns the position of each module in radians. */
  public double[] getWheelRadiusCharacterizationPositions() {
    double[] values = new double[4];
    for (int i = 0; i < 4; i++) {
      values[i] = modules[i].getWheelRadiusCharacterizationPosition();
    }
    return values;
  }

  /** Returns the average velocity of the modules in rotations/sec (Phoenix native units). */
  public double getFFCharacterizationVelocity() {
    double output = 0.0;
    for (int i = 0; i < 4; i++) {
      output += modules[i].getFFCharacterizationVelocity() / 4.0;
    }
    return output;
  }

  /** Returns the current odometry pose. */
  @AutoLogOutput(key = "Odometry/Robot")
  public Pose2d getPose() {
    return toPublicPose(poseEstimator.getEstimatedPosition());
  }

  /** Returns the current odometry rotation. */
  public Rotation2d getRotation() {
    return getPose().getRotation();
  }

  /**
   * Resets the current odometry pose. Keeps rawGyroRotation untouched so the pose estimator records
   * the offset between the physical gyro reading and the new heading; overwriting it would zero the
   * offset and let the next raw gyro sample revert the reset.
   */
  public void setPose(Pose2d pose) {
    poseExplicitlySet = true;
    Pose2d internalPose = toInternalPose(pose);
    poseEstimator.resetPosition(rawGyroRotation, getModulePositions(), internalPose);
    if (Constants.currentMode == Mode.SIM) {
      MapleSimArena.getInstance().setRobotPose(internalPose);
    }
  }

  private void applyStartupHeading(boolean isRed) {
    double initialInternalYawRad = isRed ? 0.0 : Math.PI;
    gyroIO.setYaw(Math.toDegrees(initialInternalYawRad));
    rawGyroRotation = new Rotation2d(initialInternalYawRad);
    poseEstimator =
        new SwerveDrivePoseEstimator(
            kinematics,
            rawGyroRotation,
            lastModulePositions,
            new Pose2d(0.0, 0.0, rawGyroRotation));
    startupHeadingInitialized = true;
  }

  static Pose2d toPublicPose(Pose2d internalPose) {
    Rotation2d heading =
        Rotation2d.fromRadians(
            MathUtil.angleModulus(internalPose.getRotation().getRadians() + Math.PI));
    return new Pose2d(internalPose.getTranslation(), heading);
  }

  static Pose2d toInternalPose(Pose2d publicPose) {
    Rotation2d heading =
        Rotation2d.fromRadians(
            MathUtil.angleModulus(publicPose.getRotation().getRadians() - Math.PI));
    return new Pose2d(publicPose.getTranslation(), heading);
  }

  private static ChassisSpeeds flipFrameSpeeds(ChassisSpeeds speeds) {
    return new ChassisSpeeds(
        -speeds.vxMetersPerSecond, -speeds.vyMetersPerSecond, speeds.omegaRadiansPerSecond);
  }

  private void updateOdometry() {
    double[] sampleTimestamps =
        modules[0].getOdometryTimestamps(); // All signals are sampled together
    int sampleCount = sampleTimestamps.length;
    for (int i = 0; i < sampleCount; i++) {
      // Read wheel positions and deltas from each module
      SwerveModulePosition[] modulePositions = new SwerveModulePosition[4];
      SwerveModulePosition[] moduleDeltas = new SwerveModulePosition[4];
      for (int moduleIndex = 0; moduleIndex < 4; moduleIndex++) {
        modulePositions[moduleIndex] = modules[moduleIndex].getOdometryPositions()[i];
        moduleDeltas[moduleIndex] =
            new SwerveModulePosition(
                modulePositions[moduleIndex].distanceMeters
                    - lastModulePositions[moduleIndex].distanceMeters,
                modulePositions[moduleIndex].angle);
        lastModulePositions[moduleIndex] = modulePositions[moduleIndex];
      }

      // Update gyro angle
      if (gyroInputs.connected) {
        // Use the real gyro angle
        rawGyroRotation = gyroInputs.odometryYawPositions[i];
      } else {
        // Use the angle delta from the kinematics and module deltas
        Twist2d twist = kinematics.toTwist2d(moduleDeltas);
        rawGyroRotation = rawGyroRotation.plus(new Rotation2d(twist.dtheta));
      }

      // Apply update
      poseEstimator.updateWithTime(sampleTimestamps[i], rawGyroRotation, modulePositions);
    }
  }

  /**
   * Resets odometry to match the maple-sim physics pose. Does not move the physics body — use
   * {@link #setPose(Pose2d)} when teleporting both.
   */
  public void setPoseFromSimulation(Pose2d pose) {
    rawGyroRotation = pose.getRotation();
    poseEstimator.resetPosition(rawGyroRotation, getModulePositions(), pose);
  }

  /** Adds a new timestamped vision measurement. */
  public void addVisionMeasurement(
      Pose2d visionRobotPoseMeters,
      double timestampSeconds,
      Matrix<N3, N1> visionMeasurementStdDevs) {
    poseEstimator.addVisionMeasurement(
        toInternalPose(visionRobotPoseMeters), timestampSeconds, visionMeasurementStdDevs);
  }

  /** Returns the maximum linear speed in meters per sec. */
  public double getMaxLinearSpeedMetersPerSec() {
    return TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
  }

  /** Returns the maximum angular speed in radians per sec. */
  public double getMaxAngularSpeedRadPerSec() {
    return getMaxLinearSpeedMetersPerSec() / DRIVE_BASE_RADIUS;
  }

  /** Returns an array of module translations. */
  public static Translation2d[] getModuleTranslations() {
    return new Translation2d[] {
      new Translation2d(TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY),
      new Translation2d(TunerConstants.FrontRight.LocationX, TunerConstants.FrontRight.LocationY),
      new Translation2d(TunerConstants.BackLeft.LocationX, TunerConstants.BackLeft.LocationY),
      new Translation2d(TunerConstants.BackRight.LocationX, TunerConstants.BackRight.LocationY)
    };
  }
}
