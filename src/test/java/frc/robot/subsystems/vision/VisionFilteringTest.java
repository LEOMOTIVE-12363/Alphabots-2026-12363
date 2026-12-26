package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import frc.robot.commands.match.ShootingCommand.Shooting;
import frc.robot.commands.match.ShootingCommand.ShootingConstants;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

/** Unit tests for Vision configuration and feed-jam signatures. */
class VisionFilteringTest {
  @BeforeAll
  static void setUpHal() {
    HAL.initialize(500, 0);
    SimHooks.pauseTiming();
  }

  @Test
  void singleLimelightSingletonUsesExpectedName() {
    assertEquals("limelight", Vision.mInstance.getName());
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
