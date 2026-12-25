package frc.robot.subsystems.vision;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.drive.Drive;
import frc.robot.util.LimelightHelpers;
import frc.robot.util.LimelightHelpers.PoseEstimate;
import java.util.ArrayList;
import java.util.List;
import org.littletonrobotics.junction.Logger;

/**
 * Vision localization from a single Limelight using WPILib blue pose (botpose_wpiblue). Camera pose
 * rotation points along the intake side, so it is rotated 180 deg into the robot shooter +X frame.
 *
 * <p>Each new Limelight frame is evaluated at most once (deduplicated by measurement timestamp).
 * Multi-tag solves seed and correct both position and heading; single-tag solves only correct
 * position when close to the current estimate or mutually consistent across several consecutive
 * frames (rejecting multi-modal single-tag PnP ghosts). Accepted targets are handed to {@link
 * Drive} which converges to them at a bounded slew rate so re-acquisition never teleports the pose.
 */
public class Vision extends SubsystemBase {

  public static final Vision mInstance = new Vision("limelight");
  // public static final Vision mInstance2 = new Vision("limelight-l");

  // A single-tag pose farther than this from current fused pose is treated as a suspect jump unless
  // the last few single-tag measurements form a tight cluster.
  static final double SINGLE_TAG_INNOVATION_GATE_METERS = 1.2;
  static final double SINGLE_TAG_CLUSTER_MAX_SPAN_METERS = 0.5;
  static final double SINGLE_TAG_CLUSTER_MAX_GAP_SEC = 0.5;
  static final int SINGLE_TAG_CLUSTER_MIN_SAMPLES = 3;

  private final String name;
  private final Alert disconnectedAlert;

  private boolean enabled = true;
  private boolean seededFromVision = false;
  private double lastProcessedTimestampSec = Double.NEGATIVE_INFINITY;
  private double lastSingleTagTimestampSec = Double.NEGATIVE_INFINITY;
  private final List<Pose2d> recentSingleTagPoses = new ArrayList<>();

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

  /** Publishes the robot orientation to the Limelight. */
  private void updateGyro() {
    LimelightHelpers.SetRobotOrientation(
        name,
        Drive.mInstance.getRotation().getDegrees(),
        Math.toDegrees(Drive.mInstance.getChassisSpeeds().omegaRadiansPerSecond),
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

    // Never evaluate or fuse the same Limelight measurement frame more than once.
    if (estimate.timestampSeconds <= lastProcessedTimestampSec + 1e-6) {
      Logger.recordOutput(name + "/DuplicateFrameSkipped", true);
      return;
    }
    lastProcessedTimestampSec = estimate.timestampSeconds;

    Pose2d shooterVisionPose = toShooterFramePose(estimate.pose);
    boolean accepted = false;
    boolean correctHeading = estimate.tagCount >= 2;

    if (!seededFromVision) {
      if (estimate.tagCount >= 2) {
        accepted = true;
      } else {
        recordSingleTagSample(shooterVisionPose, estimate.timestampSeconds);
        accepted =
            isSingleTagClusterConsistent(
                recentSingleTagPoses,
                SINGLE_TAG_CLUSTER_MIN_SAMPLES,
                SINGLE_TAG_CLUSTER_MAX_SPAN_METERS);
      }
      if (accepted) {
        // One-time exact startup seed so robot does not sit at (0, 0) off-field after restart.
        Drive.mInstance.setPose(shooterVisionPose);
        seededFromVision = true;
        recentSingleTagPoses.clear();
        Logger.recordOutput(name + "/VisionSeeded", true);
      }
    } else {
      Pose2d currentPose = Drive.mInstance.getPose();
      double innovationMeters =
          currentPose.getTranslation().getDistance(shooterVisionPose.getTranslation());
      if (estimate.tagCount >= 2) {
        accepted = true;
        recentSingleTagPoses.clear();
      } else {
        recordSingleTagSample(shooterVisionPose, estimate.timestampSeconds);
        boolean clusterConsistent =
            isSingleTagClusterConsistent(
                recentSingleTagPoses,
                SINGLE_TAG_CLUSTER_MIN_SAMPLES,
                SINGLE_TAG_CLUSTER_MAX_SPAN_METERS);
        accepted = innovationMeters < SINGLE_TAG_INNOVATION_GATE_METERS || clusterConsistent;
      }

      if (accepted) {
        Drive.mInstance.setVisionCorrectionTarget(shooterVisionPose, correctHeading);
      }
    }

    Logger.recordOutput(name + "/VisionAccepted", accepted);
    if (accepted) {
      Logger.recordOutput(name + "/Estimate/Pose", shooterVisionPose);
      Logger.recordOutput(name + "/Estimate/TimestampSeconds", estimate.timestampSeconds);
      Logger.recordOutput(name + "/Estimate/TagCount", estimate.tagCount);
      Logger.recordOutput(name + "/Estimate/AverageTagDistance", estimate.avgTagDist);
    }
  }

  private void recordSingleTagSample(Pose2d shooterVisionPose, double timestampSec) {
    if (timestampSec - lastSingleTagTimestampSec > SINGLE_TAG_CLUSTER_MAX_GAP_SEC) {
      recentSingleTagPoses.clear();
    }
    lastSingleTagTimestampSec = timestampSec;
    recentSingleTagPoses.add(shooterVisionPose);
    while (recentSingleTagPoses.size() > SINGLE_TAG_CLUSTER_MIN_SAMPLES) {
      recentSingleTagPoses.remove(0);
    }
  }

  /**
   * True when at least {@code minSamples} trailing poses are mutually within {@code maxSpanMeters}.
   */
  public static boolean isSingleTagClusterConsistent(
      List<Pose2d> poses, int minSamples, double maxSpanMeters) {
    if (poses == null || poses.size() < minSamples || minSamples < 2) {
      return false;
    }
    int start = poses.size() - minSamples;
    for (int i = start; i < poses.size(); i++) {
      for (int j = i + 1; j < poses.size(); j++) {
        double d = poses.get(i).getTranslation().getDistance(poses.get(j).getTranslation());
        if (d > maxSpanMeters) {
          return false;
        }
      }
    }
    return true;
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
}
