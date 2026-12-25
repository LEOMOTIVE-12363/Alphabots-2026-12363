package frc.robot.subsystems.vision;

import edu.wpi.first.math.VecBuilder;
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
 * Vision localization from a single Limelight using pure-vision WPILib blue pose (botpose_wpiblue)
 * so position and heading come from AprilTag geometry rather than echoing the gyro input. Fuses
 * accepted pose in both Demo and Match modes and seeds odometry from the first valid measurement
 * after startup.
 */
public class Vision extends SubsystemBase {

  public static final Vision mInstance = new Vision("limelight");
  // public static final Vision mInstance2 = new Vision("limelight-l");

  // Reject vision while moving faster than these thresholds; MegaTag2 degrades under speed.
  private static final double MAX_LINEAR_SPEED_MPS = 2.0;
  private static final double MAX_ANGULAR_SPEED_RAD_PER_SEC = 3.0;

  private static final double THETA_STD_DEV_MULTI_TAG_RAD = 0.3;
  private static final double THETA_STD_DEV_SINGLE_TAG_RAD = 0.8;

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

    if (!seededFromVision) {
      Drive.mInstance.setPose(estimate.pose);
      seededFromVision = true;
      Logger.recordOutput(name + "/VisionSeeded", true);
    }

    double xyStdDev = TA_TO_XY_STD_DEV_METERS.get(Math.max(0.0, LimelightHelpers.getTA(name)));
    double thetaStdDev =
        estimate.tagCount >= 2 ? THETA_STD_DEV_MULTI_TAG_RAD : THETA_STD_DEV_SINGLE_TAG_RAD;
    Drive.mInstance.addVisionMeasurement(
        estimate.pose, estimate.timestampSeconds, VecBuilder.fill(xyStdDev, xyStdDev, thetaStdDev));

    Logger.recordOutput(name + "/Estimate/Pose", estimate.pose);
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

  private static InterpolatingDoubleTreeMap taToXYStdDevMeters() {
    InterpolatingDoubleTreeMap map = new InterpolatingDoubleTreeMap();
    map.put(0.01, 1.00); // Barely visible, almost no trust
    map.put(0.046, 0.40);
    map.put(0.071, 0.35);
    map.put(0.17, 0.08); // Close tag, high trust
    return map;
  }
}
