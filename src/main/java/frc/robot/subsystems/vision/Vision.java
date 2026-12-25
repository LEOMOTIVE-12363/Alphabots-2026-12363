package frc.robot.subsystems.vision;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.drive.Drive;
import frc.robot.util.LimelightHelpers;
import frc.robot.util.LimelightHelpers.PoseEstimate;
import org.littletonrobotics.junction.Logger;

/**
 * Vision localization from a single Limelight using pure-vision WPILib blue pose (botpose_wpiblue).
 * Camera heading points toward the non-shooter side, so it is rotated 180 deg into the robot
 * shooter +X frame before fusing. First valid measurement after startup seeds odometry exactly;
 * later updates use bounded correction steps so re-acquiring tags after blind drift converges
 * smoothly.
 */
public class Vision extends SubsystemBase {

  public static final Vision mInstance = new Vision("limelight");
  // public static final Vision mInstance2 = new Vision("limelight-l");

  private static final double MAX_LINEAR_SPEED_MPS = 3.5;
  private static final double MAX_ANGULAR_SPEED_RAD_PER_SEC = 3.5;

  private static final double MIN_XY_STD_DEV_METERS = 0.25;
  private static final double THETA_STD_DEV_MULTI_TAG_RAD = 0.5;
  private static final double THETA_STD_DEV_SINGLE_TAG_RAD = 1.0;

  private static final double MAX_STEP_POS_METERS = 0.12;
  private static final double MAX_STEP_ANGLE_RAD = 0.14;

  // TA (target area, 0-100) maps to XY std dev in meters. Larger TA = closer tag = more trust.
  private static final InterpolatingDoubleTreeMap TA_TO_XY_STD_DEV_METERS = taToXYStdDevMeters();

  private final String name;
  private final Alert disconnectedAlert;

  private boolean enabled = true;
  private boolean seededFromVision = false;

  public Vision(String name) {
    super(name);
    this.name = name;
    this.disconnectedAlert =
        new Alert("Disconnected vision camera \"" + name + "\".", AlertType.kWarning);
    LimelightHelpers.SetIMUMode(name, 1);
  }

  @Override
  public void periodic() {
    if (!enabled || Drive.mInstance == null) return;

    boolean connected = isConnected();
    disconnectedAlert.set(!connected);
    Logger.recordOutput(name + "/Connected", connected);

    updateGyro();
    updateLocalization();
  }

  /** Publishes the robot orientation to the Limelight, required by MegaTag2. */
  private void updateGyro() {
    ChassisSpeeds speeds = Drive.mInstance.getChassisSpeeds();
    LimelightHelpers.SetRobotOrientation(
        name,
        Drive.mInstance.getRotation().getDegrees(),
        Math.toDegrees(speeds.omegaRadiansPerSecond),
        0.0,
        0.0,
        0.0,
        0.0);
  }

  private void updateLocalization() {
    PoseEstimate estimate = LimelightHelpers.getBotPoseEstimate_wpiBlue(name);
    if (estimate != null) {
      Logger.recordOutput(name + "/TagCount", estimate.tagCount);
      Logger.recordOutput(name + "/CameraPose", estimate.pose);
    }
    Logger.recordOutput(name + "/VisionSeeded", seededFromVision);

    if (estimate == null
        || (estimate.pose.getX() == 0.0 && estimate.pose.getY() == 0.0)
        || estimate.tagCount < 1) {
      return;
    }

    // Reject vision while moving fast; tag pose estimates degrade under speed.
    ChassisSpeeds speeds = Drive.mInstance.getChassisSpeeds();
    if (Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond) > MAX_LINEAR_SPEED_MPS
        || Math.abs(speeds.omegaRadiansPerSecond) > MAX_ANGULAR_SPEED_RAD_PER_SEC) {
      return;
    }

    Pose2d shooterVisionPose = toShooterFramePose(estimate.pose);
    double linearSpeed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);

    Pose2d measurementTarget = shooterVisionPose;
    if (!seededFromVision) {
      Drive.mInstance.setPose(shooterVisionPose);
      seededFromVision = true;
      Logger.recordOutput(name + "/VisionSeeded", true);
    } else {
      measurementTarget =
          limitCorrectionStep(
              Drive.mInstance.getPose(),
              shooterVisionPose,
              MAX_STEP_POS_METERS,
              MAX_STEP_ANGLE_RAD);
    }

    double xyStdDev =
        Math.max(
            MIN_XY_STD_DEV_METERS,
            TA_TO_XY_STD_DEV_METERS.get(Math.max(0.0, LimelightHelpers.getTA(name)))
                + 0.25 * linearSpeed);
    double thetaStdDev =
        (estimate.tagCount >= 2 ? THETA_STD_DEV_MULTI_TAG_RAD : THETA_STD_DEV_SINGLE_TAG_RAD)
            + 0.15 * Math.abs(speeds.omegaRadiansPerSecond);
    Drive.mInstance.addVisionMeasurement(
        measurementTarget,
        estimate.timestampSeconds,
        VecBuilder.fill(xyStdDev, xyStdDev, thetaStdDev));

    Logger.recordOutput(name + "/Estimate/Pose", measurementTarget);
    Logger.recordOutput(name + "/Estimate/TimestampSeconds", estimate.timestampSeconds);
    Logger.recordOutput(name + "/Estimate/TagCount", estimate.tagCount);
    Logger.recordOutput(name + "/Estimate/AverageTagDistance", estimate.avgTagDist);
  }

  /** Connected if the botpose_wpiblue array has been updated within the last 500ms. */
  private boolean isConnected() {
    return (RobotController.getFPGATime()
            - LimelightHelpers.getLimelightNTTableEntry(name, "botpose_wpiblue").getLastChange())
        < 500_000;
  }

  public void disable() {
    enabled = false;
  }

  public void enable() {
    enabled = true;
  }

  public boolean getEnabled() {
    return enabled;
  }

  public static Pose2d toShooterFramePose(Pose2d cameraPose) {
    return new Pose2d(cameraPose.getTranslation(), cameraPose.getRotation().plus(Rotation2d.kPi));
  }

  public static Pose2d limitCorrectionStep(
      Pose2d current, Pose2d target, double maxPosMeters, double maxAngleRad) {
    double dx = target.getX() - current.getX();
    double dy = target.getY() - current.getY();
    double dist = Math.hypot(dx, dy);
    double scale = dist > maxPosMeters && dist > 0 ? maxPosMeters / dist : 1.0;

    double dTheta =
        MathUtil.clamp(
            MathUtil.angleModulus(
                target.getRotation().getRadians() - current.getRotation().getRadians()),
            -maxAngleRad,
            maxAngleRad);
    double newTheta = MathUtil.angleModulus(current.getRotation().getRadians() + dTheta);
    return new Pose2d(
        current.getX() + dx * scale, current.getY() + dy * scale, new Rotation2d(newTheta));
  }

  private static InterpolatingDoubleTreeMap taToXYStdDevMeters() {
    InterpolatingDoubleTreeMap map = new InterpolatingDoubleTreeMap();
    map.put(0.01, 1.00); // Barely visible, almost no trust
    map.put(0.046, 0.40);
    map.put(0.071, 0.35);
    map.put(0.17, 0.08); // Close tag, high trust
    return map;
  }
}
