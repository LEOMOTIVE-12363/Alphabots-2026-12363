package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import frc.robot.commands.match.ShootingCommand.Shooting;
import frc.robot.commands.match.ShootingCommand.ShootingConstants;
import frc.robot.subsystems.drive.Drive;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

/** Pure-math tests for bounded vision correction and feed-jam signatures. */
class VisionFilteringTest {
  @BeforeAll
  static void setUpHal() {
    HAL.initialize(500, 0);
    SimHooks.pauseTiming();
  }

  @Test
  void boundedCorrectionNeverExceedsStepCapAndConvergesSmoothly() {
    Pose2d cur = new Pose2d(2.0, 3.0, Rotation2d.kZero);
    Pose2d target = new Pose2d(9.0, 8.0, Rotation2d.fromDegrees(150.0));
    double maxPosStep =
        Drive.VISION_POS_CORRECTION_MAX_SPEED_MPS * Drive.VISION_CORRECTION_LOOP_PERIOD_SEC;
    double maxThStepRad =
        Math.toRadians(Drive.VISION_THETA_CORRECTION_MAX_SPEED_DEG_PER_SEC)
            * Drive.VISION_CORRECTION_LOOP_PERIOD_SEC;

    int loops = 0;
    while (Math.hypot(target.getX() - cur.getX(), target.getY() - cur.getY()) > 1e-4
        && loops < 2000) {
      double[] d = Drive.computeVisionCorrectionDelta(cur, target, true);
      double stepLen = Math.hypot(d[0], d[1]);
      assertTrue(stepLen <= maxPosStep + 1e-12, "position correction step must be bounded");
      assertTrue(Math.abs(d[2]) <= maxThStepRad + 1e-12, "heading correction step must be bounded");
      cur =
          new Pose2d(
              cur.getX() + d[0], cur.getY() + d[1], cur.getRotation().plus(new Rotation2d(d[2])));
      loops++;
    }
    assertTrue(loops < 2000, "bounded correction must still converge in finite time");
    assertEquals(target.getX(), cur.getX(), 1e-3);
    assertEquals(target.getY(), cur.getY(), 1e-3);
    assertEquals(
        0.0,
        Math.abs(
            MathUtil.angleModulus(
                cur.getRotation().getRadians() - target.getRotation().getRadians())),
        1e-3);
  }

  @Test
  void headingDisabledCorrectionNeverAltersHeading() {
    Pose2d cur = new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(20.0));
    Pose2d target = new Pose2d(4.0, 5.0, Rotation2d.fromDegrees(-120.0));
    for (int i = 0; i < 10; i++) {
      double[] d = Drive.computeVisionCorrectionDelta(cur, target, false);
      assertEquals(0.0, d[2], 1e-12, "single-tag correction must not pull heading");
    }
  }

  @Test
  void singleTagClusterConsistencyRejectsAlternatingGhosts() {
    List<Pose2d> alternating = new ArrayList<>();
    // Real log signature: single-tag pose alternated between ~(14.4, 1.5) and ~(14.5, 5.6).
    for (int i = 0; i < 6; i++) {
      alternating.add(
          i % 2 == 0
              ? new Pose2d(14.4, 1.5, Rotation2d.kZero)
              : new Pose2d(14.5, 5.6, Rotation2d.kZero));
    }
    assertFalse(
        Vision.isSingleTagClusterConsistent(
            alternating, 3, Vision.SINGLE_TAG_CLUSTER_MAX_SPAN_METERS));

    List<Pose2d> clustered = new ArrayList<>();
    clustered.add(new Pose2d(14.40, 1.50, Rotation2d.kZero));
    clustered.add(new Pose2d(14.45, 1.62, Rotation2d.kZero));
    clustered.add(new Pose2d(14.38, 1.55, Rotation2d.kZero));
    assertTrue(
        Vision.isSingleTagClusterConsistent(
            clustered, 3, Vision.SINGLE_TAG_CLUSTER_MAX_SPAN_METERS));

    assertFalse(
        Vision.isSingleTagClusterConsistent(
            List.of(new Pose2d(1, 1, Rotation2d.kZero), new Pose2d(1.05, 1.0, Rotation2d.kZero)),
            3,
            0.5));
  }

  @Test
  void feederVelocityStallMatchesMeasuredHealthyVsJamRanges() {
    double setpoint = 80.0;
    // Healthy feeding runs 60-77 rot/s (never below 25).
    assertFalse(Shooting.isFeederVelocityStalled(setpoint, 67.0));
    assertFalse(Shooting.isFeederVelocityStalled(setpoint, 26.0));
    // Jammed feed in logs ran 2-17 rot/s.
    assertTrue(Shooting.isFeederVelocityStalled(setpoint, 10.0));
    assertTrue(Shooting.isFeederVelocityStalled(setpoint, 4.0));
    // Paused feed / ramping command setpoint below 40 must never count as a jam stall.
    assertFalse(Shooting.isFeederVelocityStalled(0.0, 0.0));
    assertFalse(
        Shooting.isFeederVelocityStalled(
            ShootingConstants.FEED_STALL_MIN_SETPOINT_ROTPS - 1.0, 0.0));
  }
}
