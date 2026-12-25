package frc.robot.util;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.Units;
import frc.robot.Constants;
import frc.robot.commands.match.ShootingCommand.ShootingConstants;

/**
 * Match-mode "can score into the HUB right now" rule for the Match LED indication (green when
 * ready, red otherwise). Evaluated every loop without side effects: callers supply pose, measured
 * chassis linear speed, flywheel speed, and hood position, so the result is deterministic and
 * replay-safe.
 *
 * <p>Green requires all of:
 *
 * <ul>
 *   <li>Robot enabled.
 *   <li>Robot inside its own ALLIANCE ZONE (bounded by the ROBOT STARTING LINE 158.61 in from the
 *       alliance wall). On the neutral-zone side of the HUB the black Hub Net blocks shots into the
 *       opening and G407 forbids launching into the HUB from outside the ALLIANCE ZONE.
 *   <li>Distance to HUB center inside the calibrated {@link
 *       ShootingConstants#distanceToShooterRotps} key range ({@value #MIN_SHOT_DISTANCE_M}–{@value
 *       #MAX_SHOT_DISTANCE_M} m).
 *   <li>Measured flywheel speed within {@link ShootingConstants#SHOOTER_VELOCITY_TOLERANCE_ROTPS}
 *       of the Match table target (times {@code kSpeed}, matching match {@code Shooting}).
 *   <li>Hood position within {@link ShootingConstants#HOOD_ANGLE_TOLERANCE_ROT} of the Match table
 *       target, heading toward the HUB within {@link ShootingConstants#AIM_ANGLE_TOLERANCE_RAD},
 *       and chassis linear speed below {@link ShootingConstants#CHASSIS_STOP_VELOCITY_MPS} — the
 *       same mechanism/aim gates as match {@code Shooting.isReadyToShoot()}.
 * </ul>
 */
public final class MatchShotReadiness {
  /**
   * Distance from an alliance wall to the near (center-side) edge of its ROBOT STARTING LINE tape.
   */
  public static final double ALLIANCE_ZONE_DEPTH_M = Units.Inches.of(158.61).in(Units.Meters);

  /** Field length to the alliance-wall diamond plate (official drawing FE-2026: 651.22 in). */
  public static final double FIELD_LENGTH_M = Units.Inches.of(651.22).in(Units.Meters);

  public static final double BLUE_ALLIANCE_ZONE_MAX_X_M = ALLIANCE_ZONE_DEPTH_M;
  public static final double RED_ALLIANCE_ZONE_MIN_X_M = FIELD_LENGTH_M - ALLIANCE_ZONE_DEPTH_M;

  /** Calibrated key bounds of {@link ShootingConstants#distanceToShooterRotps}, in meters. */
  public static final double MIN_SHOT_DISTANCE_M = 2.118;

  public static final double MAX_SHOT_DISTANCE_M = 5.06;

  public static final String REASON_NONE = "";
  public static final String REASON_DISABLED = "Robot disabled";
  public static final String REASON_NO_POSE = "No robot pose";
  public static final String REASON_OUTSIDE_ALLIANCE_ZONE = "Outside alliance zone (net / G407)";
  public static final String REASON_DISTANCE_OUT_OF_RANGE = "HUB distance outside shot table range";
  public static final String REASON_FLYWHEEL_NOT_AT_SPEED = "Flywheel not at speed";
  public static final String REASON_HOOD_NOT_AT_ANGLE = "Hood not at angle";
  public static final String REASON_NOT_AIMED = "Not aimed at HUB";
  public static final String REASON_CHASSIS_MOVING = "Chassis moving";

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
      String blockReason) {
    public boolean canShoot() {
      return enabled
          && inAllianceZone
          && distanceInRange
          && flywheelReady
          && hoodReady
          && aimReady
          && chassisStopped;
    }
  }

  private MatchShotReadiness() {}

  public static Translation2d hubLocation(boolean isRedAlliance) {
    return isRedAlliance
        ? Constants.FieldConstants.RED_HUB_LOCATION
        : Constants.FieldConstants.BLUE_HUB_LOCATION;
  }

  /** True when the robot center is on its own alliance side of the ROBOT STARTING LINE. */
  public static boolean isInAllianceZone(boolean isRedAlliance, Pose2d pose) {
    if (pose == null) {
      return false;
    }
    return isRedAlliance
        ? pose.getX() >= RED_ALLIANCE_ZONE_MIN_X_M
        : pose.getX() <= BLUE_ALLIANCE_ZONE_MAX_X_M;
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
          enabled, false, false, false, false, false, false, 0.0, 0.0, 0.0, REASON_NO_POSE);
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

    String blockReason = REASON_NONE;
    if (!enabled) {
      blockReason = REASON_DISABLED;
    } else if (!inAllianceZone) {
      blockReason = REASON_OUTSIDE_ALLIANCE_ZONE;
    } else if (!distanceInRange) {
      blockReason = REASON_DISTANCE_OUT_OF_RANGE;
    } else if (!flywheelReady) {
      blockReason = REASON_FLYWHEEL_NOT_AT_SPEED;
    } else if (!hoodReady) {
      blockReason = REASON_HOOD_NOT_AT_ANGLE;
    } else if (!aimReady) {
      blockReason = REASON_NOT_AIMED;
    } else if (!chassisStopped) {
      blockReason = REASON_CHASSIS_MOVING;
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
        blockReason);
  }
}
