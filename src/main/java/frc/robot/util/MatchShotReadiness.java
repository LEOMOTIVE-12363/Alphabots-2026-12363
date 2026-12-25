package frc.robot.util;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.Constants;
import frc.robot.FieldLayout;
import frc.robot.commands.match.FerryCommand.Ferry;
import frc.robot.commands.match.FerryCommand.FerryConstants;
import frc.robot.commands.match.ShootingCommand.ShootingConstants;

/**
 * Match-mode LED zone rule ({@link #evaluate}): tells the driver whether pressing RT from the
 * current position performs a calibrated scoring shot or a ferry pass back to the alliance side
 * (green), or neither (red). Mechanism readiness fields are still computed for dashboard/log
 * diagnostics, but no longer gate the LED color (so driving into a valid zone shows steady green
 * instead of flickering).
 *
 * <p>Green requires robot enabled, non-null pose, and one of:
 *
 * <ul>
 *   <li><b>Scoring shot zone:</b> inside the alliance zone ({@link
 *       FieldLayout#isPoseWithinAllianceZone} — the exact region where Match RT runs {@code
 *       Shooting}) and distance to the HUB within calibrated table range ({@value
 *       #MIN_SHOT_DISTANCE_M} to {@value #MAX_SHOT_DISTANCE_M} m).
 *   <li><b>Ferry pass zone:</b> outside the alliance shooting zone (where Match RT runs {@code
 *       Ferry} and Ferry has an active target) and distance to the selected ferry landing target
 *       within the calibrated ferry drum table key range (so the pass can actually reach our side).
 * </ul>
 */
public final class MatchShotReadiness {
  /** Calibrated key bounds of {@link ShootingConstants#distanceToShooterRotps}, in meters. */
  public static final double MIN_SHOT_DISTANCE_M = 2.118;

  public static final double MAX_SHOT_DISTANCE_M = 5.06;

  /** Calibrated key bounds of the ferry drum table, in meters to ferry landing target. */
  public static final double MIN_FERRY_DISTANCE_M = FerryConstants.MIN_FERRY_DISTANCE_M;

  public static final double MAX_FERRY_DISTANCE_M = FerryConstants.MAX_FERRY_DISTANCE_M;

  public static final String REASON_NONE = "";
  public static final String REASON_DISABLED = "Robot disabled";
  public static final String REASON_NO_POSE = "No robot pose";
  public static final String REASON_DISTANCE_OUT_OF_RANGE = "HUB shot distance out of range";
  public static final String REASON_FERRY_OUT_OF_RANGE = "Ferry pass distance out of range";

  public record Evaluation(
      boolean enabled,
      boolean inAllianceZone,
      boolean distanceInRange,
      boolean flywheelReady,
      boolean hoodReady,
      boolean aimReady,
      boolean chassisStopped,
      double distanceToHubMeters,
      double targetDrumRotps,
      double targetHoodRot,
      String blockReason,
      boolean scoringShotAllowed,
      boolean ferryAllowed,
      double ferryTargetDistanceMeters) {
    public boolean canShoot() {
      return enabled && (scoringShotAllowed || ferryAllowed);
    }
  }

  private MatchShotReadiness() {}

  public static Translation2d hubLocation(boolean isRedAlliance) {
    return isRedAlliance
        ? Constants.FieldConstants.RED_HUB_LOCATION
        : Constants.FieldConstants.BLUE_HUB_LOCATION;
  }

  /** True when the robot center is in the alliance shooting zone shared with Match RT. */
  public static boolean isInAllianceZone(boolean isRedAlliance, Pose2d pose) {
    if (pose == null) {
      return false;
    }
    return FieldLayout.isPoseWithinAllianceZone(isRedAlliance, pose);
  }

  public static double distanceToHubMeters(Pose2d pose, boolean isRedAlliance) {
    return pose.getTranslation().getDistance(hubLocation(isRedAlliance));
  }

  public static double drumTargetRotps(double distanceMeters) {
    return ShootingConstants.distanceToShooterRotps.get(distanceMeters)
        * ShootingConstants.kSpeed.getAsDouble();
  }

  public static double hoodTargetRot(double distanceMeters) {
    return ShootingConstants.distanceToHoodDeg.get(distanceMeters) / 360.0;
  }

  public static double aimErrorRad(Pose2d pose, boolean isRedAlliance) {
    Rotation2d angleToHub = hubLocation(isRedAlliance).minus(pose.getTranslation()).getAngle();
    return MathUtil.angleModulus(angleToHub.getRadians() - pose.getRotation().getRadians());
  }

  public static Evaluation evaluate(
      boolean enabled,
      boolean isRedAlliance,
      Pose2d pose,
      double chassisLinearSpeedMps,
      double drumVelocityRotps,
      double hoodPositionRot) {
    if (pose == null) {
      return new Evaluation(
          enabled,
          false,
          false,
          false,
          false,
          false,
          false,
          0.0,
          0.0,
          0.0,
          REASON_NO_POSE,
          false,
          false,
          0.0);
    }

    double distance = distanceToHubMeters(pose, isRedAlliance);
    double targetDrumRotps = drumTargetRotps(distance);
    double targetHoodRot = hoodTargetRot(distance);

    boolean inAllianceZone = isInAllianceZone(isRedAlliance, pose);
    boolean distanceInRange = distance >= MIN_SHOT_DISTANCE_M && distance <= MAX_SHOT_DISTANCE_M;
    boolean flywheelReady =
        Math.abs(drumVelocityRotps - targetDrumRotps)
            < ShootingConstants.SHOOTER_VELOCITY_TOLERANCE_ROTPS;
    boolean hoodReady =
        Math.abs(hoodPositionRot - targetHoodRot) < ShootingConstants.HOOD_ANGLE_TOLERANCE_ROT;
    boolean aimReady =
        Math.abs(aimErrorRad(pose, isRedAlliance)) < ShootingConstants.AIM_ANGLE_TOLERANCE_RAD;
    boolean chassisStopped = chassisLinearSpeedMps < ShootingConstants.CHASSIS_STOP_VELOCITY_MPS;

    Ferry.FerryTarget ferryTarget = Ferry.computeFerryTarget(isRedAlliance, pose);
    double ferryDistance =
        ferryTarget.active() ? pose.getTranslation().getDistance(ferryTarget.target()) : 0.0;
    boolean ferryInRange =
        ferryTarget.active()
            && ferryDistance >= MIN_FERRY_DISTANCE_M
            && ferryDistance <= MAX_FERRY_DISTANCE_M;

    boolean scoringShotAllowed = inAllianceZone && distanceInRange;
    boolean ferryAllowed = !inAllianceZone && ferryInRange;
    boolean canShoot = enabled && (scoringShotAllowed || ferryAllowed);

    String blockReason = REASON_NONE;
    if (!enabled) {
      blockReason = REASON_DISABLED;
    } else if (!canShoot) {
      blockReason = inAllianceZone ? REASON_DISTANCE_OUT_OF_RANGE : REASON_FERRY_OUT_OF_RANGE;
    }

    return new Evaluation(
        enabled,
        inAllianceZone,
        distanceInRange,
        flywheelReady,
        hoodReady,
        aimReady,
        chassisStopped,
        distance,
        targetDrumRotps,
        targetHoodRot,
        blockReason,
        scoringShotAllowed,
        ferryAllowed,
        ferryDistance);
  }
}
