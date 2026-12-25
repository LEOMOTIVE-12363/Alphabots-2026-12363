package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import org.junit.jupiter.api.Test;

class DriveFrameConversionTest {
  @Test
  void visionPoseConvertedToInternalReadsBackAsSamePublicPose() {
    for (double deg : new double[] {-175.0, -90.0, 0.0, 40.0, 120.0, 175.0}) {
      Pose2d visionPose = new Pose2d(4.2, 3.1, Rotation2d.fromDegrees(deg));
      Pose2d readBack = Drive.toPublicPose(Drive.toInternalPose(visionPose));

      double angleDiff =
          MathUtil.angleModulus(
              readBack.getRotation().getRadians() - visionPose.getRotation().getRadians());
      assertEquals(0.0, angleDiff, 1e-6);
      assertEquals(visionPose.getX(), readBack.getX(), 1e-9);
      assertEquals(visionPose.getY(), readBack.getY(), 1e-9);
    }
  }

  @Test
  void unconvertedVisionHeadingWouldProduceOppositePublicHeading() {
    Pose2d rawWithoutConversion = new Pose2d(4.2, 3.1, Rotation2d.fromDegrees(40.0));
    Pose2d readBack = Drive.toPublicPose(rawWithoutConversion);
    double angleDiff =
        MathUtil.angleModulus(
            readBack.getRotation().getRadians() - Rotation2d.fromDegrees(-140.0).getRadians());
    assertEquals(0.0, angleDiff, 1e-6);
  }
}
