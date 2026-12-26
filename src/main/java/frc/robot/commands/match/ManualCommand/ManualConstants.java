package frc.robot.commands.match.ManualCommand;

import frc.robot.util.LoggedTunableNumber;

public final class ManualConstants {
  // Calibrated to the 2.118 m HUB shot (table 52.61 * kSpeed 1.06 = 55.77 rot/s, hood 8.85 deg).
  // Uses MatchManual/* NT keys so Demo Manual defaults (50 rot/s, 0 deg) cannot overwrite them.
  public static final LoggedTunableNumber ShooterRotpsTunable =
      new LoggedTunableNumber("MatchManual/ShooterRotps", 55.77);
  public static final LoggedTunableNumber HoodDegTunable =
      new LoggedTunableNumber("MatchManual/HoodDegree", 8.85);
  public static final LoggedTunableNumber IndexerRotpsTunable =
      new LoggedTunableNumber("MatchManual/IndexerRotps", 80);
  public static final LoggedTunableNumber IntakeRollerRotpsTunable =
      new LoggedTunableNumber("MatchManual/IntakeRollerRotps", 40);
  public static final LoggedTunableNumber FeederRotpsTunable =
      new LoggedTunableNumber("MatchManual/FeederRotps", 80);

  public static final double SHOOTER_VELOCITY_TOLERANCE_ROTPS = 1.0;
  public static final double HOOD_ANGLE_TOLERANCE_ROT = 0.02;

  private ManualConstants() {}
}
