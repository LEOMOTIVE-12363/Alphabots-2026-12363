package frc.robot.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import frc.robot.FieldLayout;
import frc.robot.commands.match.FerryCommand.Ferry;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

/** Pure-rule tests for the Match LED zone-action rule (green = scoring shot or ferry pass zone). */
class MatchShotReadinessTest {
  private static final double DISTANCE_M = 3.05;

  @BeforeAll
  static void setUpHal() {
    HAL.initialize(500, 0);
    SimHooks.pauseTiming();
  }

  private static Pose2d aimedPose(boolean isRedAlliance, double distanceMeters) {
    Translation2d hub = MatchShotReadiness.hubLocation(isRedAlliance);
    double x = isRedAlliance ? hub.getX() + distanceMeters : hub.getX() - distanceMeters;
    Translation2d toHub = hub.minus(new Translation2d(x, hub.getY()));
    return new Pose2d(x, hub.getY(), toHub.getAngle());
  }

  private static MatchShotReadiness.Evaluation eval(boolean enabled, boolean red, Pose2d pose) {
    return MatchShotReadiness.evaluate(enabled, red, pose, 2.0, 0.0, 0.0);
  }

  @Test
  void scoringShotZoneIsGreenEvenWithFlywheelOffAndMoving() {
    for (boolean red : new boolean[] {false, true}) {
      Pose2d pose = aimedPose(red, DISTANCE_M);
      MatchShotReadiness.Evaluation e = eval(true, red, pose);
      assertTrue(e.inAllianceZone(), "3.05m on own HUB side must be inside alliance shooting zone");
      assertTrue(e.distanceInRange());
      assertTrue(e.canShoot(), "valid scoring zone must be green regardless of drum/hood state");
      assertFalse(e.flywheelReady(), "diagnostic flywheelReady must still report actual off-speed");
      assertEquals(MatchShotReadiness.REASON_NONE, e.blockReason());
    }
  }

  @Test
  void disabledAndNullPoseAreRedWithExplicitReason() {
    Pose2d pose = aimedPose(false, DISTANCE_M);
    MatchShotReadiness.Evaluation disabled = eval(false, false, pose);
    assertFalse(disabled.canShoot());
    assertEquals(MatchShotReadiness.REASON_DISABLED, disabled.blockReason());

    MatchShotReadiness.Evaluation noPose = eval(true, false, null);
    assertFalse(noPose.canShoot());
    assertEquals(MatchShotReadiness.REASON_NO_POSE, noPose.blockReason());
  }

  @Test
  void shotDistanceOutsideCalibratedRangeInAllianceZoneIsRed() {
    // Close point 1.5 m from Blue HUB (inside alliance zone, below 2.118 m min key).
    Pose2d closePose = aimedPose(false, 1.5);
    MatchShotReadiness.Evaluation closeE = eval(true, false, closePose);
    assertTrue(closeE.inAllianceZone());
    assertFalse(closeE.distanceInRange());
    assertFalse(closeE.canShoot());
    assertEquals(MatchShotReadiness.REASON_DISTANCE_OUT_OF_RANGE, closeE.blockReason());

    // Far corner on alliance wall: inside alliance zone but >5.06 m from HUB.
    double fieldLen = FieldLayout.FIELD_LENGTH.in(Units.Meters);
    for (boolean red : new boolean[] {false, true}) {
      double x = red ? fieldLen - 0.1 : 0.1;
      Pose2d farPose = new Pose2d(x, 0.1, Rotation2d.kZero);
      MatchShotReadiness.Evaluation farE = eval(true, red, farPose);
      assertTrue(farE.inAllianceZone(), "wall corner must still be in alliance zone");
      assertFalse(farE.distanceInRange(), "distance to HUB exceeds 5.06m table max");
      assertFalse(farE.canShoot());
      assertEquals(MatchShotReadiness.REASON_DISTANCE_OUT_OF_RANGE, farE.blockReason());
    }
  }

  @Test
  void ferryZoneIsGreenOnlyWhenPassTargetDistanceInRange() {
    // Find a neutral-zone ferry pose whose ferry target distance sits comfortably inside table
    // range.
    Pose2d ferryGreenPose = null;
    for (double x = 5.5; x <= 9.0; x += 0.1) {
      Pose2d cand = new Pose2d(x, 5.5, Rotation2d.kZero);
      MatchShotReadiness.Evaluation e = eval(true, false, cand);
      if (!e.inAllianceZone() && e.ferryAllowed()) {
        ferryGreenPose = cand;
        break;
      }
    }
    assertTrue(ferryGreenPose != null, "expected at least one ferry-in-range pose in neutral zone");
    MatchShotReadiness.Evaluation e = eval(true, false, ferryGreenPose);
    assertFalse(e.inAllianceZone());
    assertTrue(e.ferryAllowed());
    assertTrue(e.canShoot(), "ferry-capable pose must be green even with flywheel off");

    // Mirror on Red must also be green in corresponding mirrored ferry zone.
    double fieldLen = FieldLayout.FIELD_LENGTH.in(Units.Meters);
    Pose2d mirrorRed =
        new Pose2d(
            fieldLen - ferryGreenPose.getX(),
            (FieldLayout.FIELD_WIDTH.in(Units.Meters) - ferryGreenPose.getY()),
            Rotation2d.kZero);
    MatchShotReadiness.Evaluation redE = eval(true, true, mirrorRed);
    assertTrue(redE.canShoot(), "mirrored ferry pass zone on Red must also be green");

    // Deep opponent side far from alliance ferry landing target is red with ferry reason.
    Pose2d farBlue = new Pose2d(14.5, 4.0, Rotation2d.kZero);
    MatchShotReadiness.Evaluation farE = eval(true, false, farBlue);
    assertFalse(farE.inAllianceZone());
    assertTrue(farE.ferryTargetDistanceMeters() > MatchShotReadiness.MAX_FERRY_DISTANCE_M);
    assertFalse(farE.canShoot());
    assertEquals(MatchShotReadiness.REASON_FERRY_OUT_OF_RANGE, farE.blockReason());
  }

  @Test
  void ferryTargetSelectionMatchesFerryCommandSharedHelper() {
    Pose2d p = new Pose2d(7.3, 2.2, Rotation2d.kZero);
    Ferry.FerryTarget ft = Ferry.computeFerryTarget(false, p);
    assertTrue(ft.active(), "outside alliance zone ferry target must be active");
    assertFalse(FieldLayout.isPoseWithinAllianceZone(false, p));
    assertTrue(
        p.getTranslation().getDistance(ft.target()) > MatchShotReadiness.MIN_SHOT_DISTANCE_M - 1.0);
  }
}
