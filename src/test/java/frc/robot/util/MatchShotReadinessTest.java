package frc.robot.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import frc.robot.commands.match.ShootingCommand.ShootingConstants;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

/** Pure-rule tests for the Match LED green/red shot-readiness gate. */
class MatchShotReadinessTest {
  private static final double DISTANCE_M = 3.05;

  @BeforeAll
  static void setUpHal() {
    HAL.initialize(500, 0);
    SimHooks.pauseTiming();
  }

  /**
   * Pose at {@code distanceMeters} from the alliance HUB along its alliance-side X axis, aimed at
   * it.
   */
  private static Pose2d aimedPose(boolean isRedAlliance, double distanceMeters) {
    Translation2d hub = MatchShotReadiness.hubLocation(isRedAlliance);
    double x = isRedAlliance ? hub.getX() + distanceMeters : hub.getX() - distanceMeters;
    Translation2d toHub = hub.minus(new Translation2d(x, hub.getY()));
    return new Pose2d(x, hub.getY(), toHub.getAngle());
  }

  private static MatchShotReadiness.Evaluation evaluateReady(boolean isRedAlliance, Pose2d pose) {
    double distance = MatchShotReadiness.distanceToHubMeters(pose, isRedAlliance);
    return MatchShotReadiness.evaluate(
        true,
        isRedAlliance,
        pose,
        0.0,
        MatchShotReadiness.drumTargetRotps(distance),
        MatchShotReadiness.hoodTargetRot(distance));
  }

  @Test
  void blueAndRedShotsAreReadyWhenAllGatesMet() {
    for (boolean red : new boolean[] {false, true}) {
      Pose2d pose = aimedPose(red, DISTANCE_M);
      MatchShotReadiness.Evaluation eval = evaluateReady(red, pose);
      assertTrue(eval.canShoot(), "all gates met -> ready (red=" + red + ")");
      assertEquals(MatchShotReadiness.REASON_NONE, eval.blockReason());
      assertTrue(eval.inAllianceZone());
      assertTrue(eval.distanceInRange());
      assertTrue(eval.flywheelReady());
      assertTrue(eval.hoodReady());
      assertTrue(eval.aimReady());
      assertTrue(eval.chassisStopped());
    }
  }

  @Test
  void flywheelSpeedMustBeWithinMatchTolerance() {
    Pose2d pose = aimedPose(false, DISTANCE_M);
    double target = MatchShotReadiness.drumTargetRotps(DISTANCE_M);
    double hoodTarget = MatchShotReadiness.hoodTargetRot(DISTANCE_M);
    double tol = ShootingConstants.SHOOTER_VELOCITY_TOLERANCE_ROTPS;

    assertTrue(MatchShotReadiness.evaluate(true, false, pose, 0.0, target, hoodTarget).canShoot());
    assertTrue(
        MatchShotReadiness.evaluate(true, false, pose, 0.0, target + tol * 0.8, hoodTarget)
            .canShoot());
    assertTrue(
        MatchShotReadiness.evaluate(true, false, pose, 0.0, target - tol * 0.8, hoodTarget)
            .canShoot());

    MatchShotReadiness.Evaluation slow =
        MatchShotReadiness.evaluate(true, false, pose, 0.0, target - tol - 0.2, hoodTarget);
    assertFalse(slow.canShoot());
    assertFalse(slow.flywheelReady());
    assertEquals(MatchShotReadiness.REASON_FLYWHEEL_NOT_AT_SPEED, slow.blockReason());

    MatchShotReadiness.Evaluation stopped =
        MatchShotReadiness.evaluate(true, false, pose, 0.0, 0.0, hoodTarget);
    assertFalse(stopped.canShoot());
    assertFalse(stopped.flywheelReady());
  }

  @Test
  void behindHubNetIsRedEvenAtPerfectFlywheelSpeedAndAim() {
    // Blue robot in the NEUTRAL ZONE on the far (net) side of the Blue HUB, 3.05 m away and aiming
    // straight at the HUB: distance, flywheel, hood and heading all match, position must block.
    Translation2d blueHub = MatchShotReadiness.hubLocation(false);
    Pose2d blueBehindNet =
        new Pose2d(blueHub.getX() + DISTANCE_M, blueHub.getY(), Rotation2d.k180deg);
    MatchShotReadiness.Evaluation blueEval = evaluateReady(false, blueBehindNet);
    assertTrue(blueEval.distanceInRange(), "test point must be inside distance range");
    assertFalse(blueEval.inAllianceZone());
    assertTrue(blueEval.flywheelReady());
    assertTrue(blueEval.aimReady());
    assertFalse(blueEval.canShoot());
    assertEquals(MatchShotReadiness.REASON_OUTSIDE_ALLIANCE_ZONE, blueEval.blockReason());

    // Just past the ROBOT STARTING LINE (between alliance-zone line and hub center).
    Pose2d pastStartLine =
        new Pose2d(MatchShotReadiness.BLUE_ALLIANCE_ZONE_MAX_X_M + 0.05, 0.5, Rotation2d.kZero);
    Pose2d aimedPastStart =
        new Pose2d(
            pastStartLine.getX(),
            pastStartLine.getY(),
            blueHub.minus(pastStartLine.getTranslation()).getAngle());
    MatchShotReadiness.Evaluation pastEval = evaluateReady(false, aimedPastStart);
    assertFalse(pastEval.inAllianceZone());
    assertFalse(pastEval.canShoot());
    assertEquals(MatchShotReadiness.REASON_OUTSIDE_ALLIANCE_ZONE, pastEval.blockReason());

    // Mirror on Red: neutral-zone side of Red HUB (x < red hub X).
    Translation2d redHub = MatchShotReadiness.hubLocation(true);
    Pose2d redBehindNet = new Pose2d(redHub.getX() - DISTANCE_M, redHub.getY(), Rotation2d.kZero);
    MatchShotReadiness.Evaluation redEval = evaluateReady(true, redBehindNet);
    assertFalse(redEval.inAllianceZone());
    assertFalse(redEval.canShoot());
    assertEquals(MatchShotReadiness.REASON_OUTSIDE_ALLIANCE_ZONE, redEval.blockReason());
  }

  @Test
  void distanceOutsideCalibratedTableRangeIsRedEvenInsideAllianceZone() {
    Translation2d blueHub = MatchShotReadiness.hubLocation(false);

    Pose2d tooClose = aimedPose(false, 1.5); // x ≈ 3.12 m, inside alliance zone
    MatchShotReadiness.Evaluation closeEval = evaluateReady(false, tooClose);
    assertTrue(closeEval.inAllianceZone());
    assertFalse(closeEval.distanceInRange());
    assertFalse(closeEval.canShoot());
    assertEquals(MatchShotReadiness.REASON_DISTANCE_OUT_OF_RANGE, closeEval.blockReason());

    Pose2d farCorner = new Pose2d(0.2, 0.4, Rotation2d.kZero);
    Pose2d farAimed =
        new Pose2d(
            farCorner.getX(),
            farCorner.getY(),
            blueHub.minus(farCorner.getTranslation()).getAngle());
    MatchShotReadiness.Evaluation farEval = evaluateReady(false, farAimed);
    assertTrue(farEval.inAllianceZone());
    assertFalse(farEval.distanceInRange());
    assertFalse(farEval.canShoot());
    assertEquals(MatchShotReadiness.REASON_DISTANCE_OUT_OF_RANGE, farEval.blockReason());
  }

  @Test
  void hoodAimChassisAndDisabledGatesBlockGreen() {
    Pose2d pose = aimedPose(false, DISTANCE_M);
    double drum = MatchShotReadiness.drumTargetRotps(DISTANCE_M);
    double hood = MatchShotReadiness.hoodTargetRot(DISTANCE_M);

    MatchShotReadiness.Evaluation hoodBad =
        MatchShotReadiness.evaluate(
            true, false, pose, 0.0, drum, hood + ShootingConstants.HOOD_ANGLE_TOLERANCE_ROT + 0.01);
    assertFalse(hoodBad.canShoot());
    assertTrue(hoodBad.flywheelReady());
    assertEquals(MatchShotReadiness.REASON_HOOD_NOT_AT_ANGLE, hoodBad.blockReason());

    Pose2d rotatedAway =
        new Pose2d(
            pose.getTranslation(),
            pose.getRotation()
                .plus(new Rotation2d(ShootingConstants.AIM_ANGLE_TOLERANCE_RAD + 0.05)));
    MatchShotReadiness.Evaluation aimBad =
        MatchShotReadiness.evaluate(true, false, rotatedAway, 0.0, drum, hood);
    assertFalse(aimBad.canShoot());
    assertEquals(MatchShotReadiness.REASON_NOT_AIMED, aimBad.blockReason());

    MatchShotReadiness.Evaluation moving =
        MatchShotReadiness.evaluate(
            true, false, pose, ShootingConstants.CHASSIS_STOP_VELOCITY_MPS + 0.2, drum, hood);
    assertFalse(moving.canShoot());
    assertEquals(MatchShotReadiness.REASON_CHASSIS_MOVING, moving.blockReason());

    MatchShotReadiness.Evaluation disabled =
        MatchShotReadiness.evaluate(false, false, pose, 0.0, drum, hood);
    assertFalse(disabled.canShoot());
    assertEquals(MatchShotReadiness.REASON_DISABLED, disabled.blockReason());

    MatchShotReadiness.Evaluation nullPose =
        MatchShotReadiness.evaluate(true, false, null, 0.0, drum, hood);
    assertFalse(nullPose.canShoot());
  }
}
