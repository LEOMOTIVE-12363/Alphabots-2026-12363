package frc.robot.commands.match.ShootingCommand;

import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.util.Units;
import frc.robot.util.LoggedTunableNumber;

public final class ShootingConstants {
  // Feed speeds applied once we transition into the SHOOT state.
  public static final LoggedTunableNumber IndexerRotpsTunable =
      new LoggedTunableNumber("Shooting/IndexerRotps", 80);
  public static final LoggedTunableNumber IntakeRollerRotpsTunable =
      new LoggedTunableNumber("Shooting/IntakeRollerRotps", 40);
  public static final LoggedTunableNumber FeederRotpsTunable =
      new LoggedTunableNumber("Shooting/FeederRotps", 80);

  // Readiness tolerances used to decide when AIM is satisfied and we may shoot.
  public static final double SHOOTER_VELOCITY_TOLERANCE_ROTPS = 1.;
  public static final double HOOD_ANGLE_TOLERANCE_ROT = 0.02;
  public static final double AIM_ANGLE_TOLERANCE_RAD = Units.degreesToRadians(15.0);

  // AIM -> SHOOT fires only after everything has been continuously ready for this long,
  // so a single lucky velocity sample inside the tolerance band cannot start the volley.
  public static final double READY_DEBOUNCE_SEC = 0.15;

  // Left-stick deadband for repositioning during AIM. Matches teleop drive deadband.
  public static final double DRIVE_DEADBAND = 0.03;

  // Chassis must be below this measured linear speed (m/s) to count as stopped for shooting.
  public static final double CHASSIS_STOP_VELOCITY_MPS = 0.08;

  // Inside this heading error the omega command is zeroed. Errors this small produce omega
  // commands below what the swerve can execute; static friction turns them into a ~5 Hz
  // limit-cycle wiggle. 1 deg of heading is ~9 cm lateral at 5 m, well inside the HUB.
  public static final double AIM_ERROR_DEADBAND_RAD = Units.degreesToRadians(2);

  // Aim heading controller (profiled). Gains carry over from the pre-profile aim controller
  // (verified: no overshoot, well damped); the trapezoid constraints are inherited from the
  // field-proven teleop snap-to-angle controller in DriveCommandsConstants as a first guess.
  public static final double AIM_KP = 5.0;
  // 0.4 damps the pass-through at the goal (same value as the teleop snap controller).
  public static final double AIM_KD = 0.4;
  public static final double AIM_MAX_VELOCITY_RAD_PER_SEC = 8.0;
  // aimtest2: planned 20 rad/s^2 decel but the chassis only achieved ~17.5 (0.35 rad
  // overshoot from 3.5 rad/s). 10 leaves headroom so the profile brakes early enough.
  public static final double AIM_MAX_ACCELERATION_RAD_PER_SEC2 = 10.0;

  // Feed jam detection during SHOOT/RETRACT (normal velocity-closed-loop feed). Two independent
  // triggers, whichever fires first enters UNJAM:
  // 1) Current stall: max stator current across BOTH indexer motors and BOTH feeder motors stays
  //    above INDEXER_JAM_CURRENT_AMPS for INDEXER_JAM_DEBOUNCE_SEC. Energy-save mode commands 50 A
  //    torque current so it stays below this threshold.
  // 2) Feeder velocity stall: feeder velocity setpoint exceeds FEED_STALL_MIN_SETPOINT_ROTPS while
  //    measured feeder speed stays below FEED_STALL_VELOCITY_ROTPS for FEED_STALL_DEBOUNCE_SEC.
  //    Field logs showed smooth shots never stay below 25 rot/s for 0.4 s after ramp-up, whereas
  //    wedged balls stall the feeder at 2-17 rot/s for 3-6 s with oscillating currents that used to
  //    reset a single 90 A / 0.2 s debouncer forever.
  public static final double INDEXER_JAM_CURRENT_AMPS = 70.0;
  public static final double INDEXER_JAM_DEBOUNCE_SEC = 0.3;
  public static final double FEED_STALL_VELOCITY_ROTPS = 25.0;
  public static final double FEED_STALL_MIN_SETPOINT_ROTPS = 40.0;
  public static final double FEED_STALL_DEBOUNCE_SEC = 0.4;

  // Unjam response: run the indexer backwards (rot/s, velocity setpoint) and feeder backwards at
  // voltage (V, open-loop setV request; legacy NT key names kept for compatibility) for this long,
  // then resume the volley.
  public static final LoggedTunableNumber UNJAM_INDEXER_Current =
      new LoggedTunableNumber("Shooting/UnjamIndexerCurrent", 50);
  public static final LoggedTunableNumber UNJAM_Feeder_Current =
      new LoggedTunableNumber("Shooting/UnjamFeederCurrent", 6.0);
  public static final LoggedTunableNumber UNJAM_DURATION_SEC =
      new LoggedTunableNumber("Shooting/UnjamDurationSec", 0.5);

  // Flywheel recovery gate during SHOOT/RETRACT velocity feed: if drum speed drops more than
  // FLYWHEEL_RECOVERY_DROP_ROTPS below target for FLYWHEEL_RECOVERY_DEBOUNCE_SEC, pause feeding so
  // the flywheel can recover instead of stuffing more balls into a slow drum. Resumes once within
  // FLYWHEEL_RECOVERY_RESUME_DROP_ROTPS, bounded by FLYWHEEL_RECOVERY_MAX_HOLD_SEC.
  public static final double FLYWHEEL_RECOVERY_DROP_ROTPS = 5.0;
  public static final double FLYWHEEL_RECOVERY_DEBOUNCE_SEC = 0.2;
  public static final double FLYWHEEL_RECOVERY_RESUME_DROP_ROTPS = 2.0;
  public static final double FLYWHEEL_RECOVERY_MAX_HOLD_SEC = 0.5;

  // Once SHOOT starts and the CANrange reports a long-distance reading, wait this long (seconds)
  // before retracting the intake.
  public static final LoggedTunableNumber RETRACT_DELAY_SEC =
      new LoggedTunableNumber("Shooting/retract_delay", 0.2);
  // Intake deploy position to retract to, in centimeters.
  public static final LoggedTunableNumber INTAKE_RETRACT_POSITION_CM =
      new LoggedTunableNumber("Shooting/retract", 35);

  // Distance (meters, robot to HUB) -> shooter flywheel velocity (motor rot/s).
  public static final InterpolatingDoubleTreeMap distanceToShooterRotps =
      new InterpolatingDoubleTreeMap();

  // Distance (meters, robot to HUB) -> hood angle (mechanism degrees).
  public static final InterpolatingDoubleTreeMap distanceToHoodDeg =
      new InterpolatingDoubleTreeMap();

  // Live global multiplier on top of distanceToShooterRotps (default 1.0 = use table values
  // directly). Balls landing SHORT -> raise, LONG -> lower. Tune live in Match with D-pad
  // Up/Down (+-0.01) or NT key /Tuning/Shooting/kSpeedNear.
  public static final LoggedTunableNumber kSpeed =
      new LoggedTunableNumber("Shooting/kSpeedNear", 1.04);

  static {
    // Hand-editable distance lookup table (robot center to HUB, meters):
    //   distance (m) -> flywheel speed (motor rot/s)
    //   distance (m) -> hood angle (deg)
    // Initialized with the calibrated speeds (formerly simDrumRotps * 1.12) and hood angles;
    // edit individual points directly here on the field.
    distanceToShooterRotps.put(2.118, 52.61);
    distanceToShooterRotps.put(2.54, 54.82);
    distanceToShooterRotps.put(3.05, 57.56);
    distanceToShooterRotps.put(3.53, 60.18);
    distanceToShooterRotps.put(4.15, 63.64);
    distanceToShooterRotps.put(4.55, 65.91);
    distanceToShooterRotps.put(5.06, 68.87);

    distanceToHoodDeg.put(2.118, 8.85);
    distanceToHoodDeg.put(2.54, 11.69);
    distanceToHoodDeg.put(3.05, 14.70);
    distanceToHoodDeg.put(3.53, 17.11);
    distanceToHoodDeg.put(4.15, 19.62);
    distanceToHoodDeg.put(4.55, 20.88);
    distanceToHoodDeg.put(5.06, 22.07);
  }

  private ShootingConstants() {}
}
