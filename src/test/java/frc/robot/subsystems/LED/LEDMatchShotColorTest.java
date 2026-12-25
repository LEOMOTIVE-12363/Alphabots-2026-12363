package frc.robot.subsystems.LED;

import static org.junit.jupiter.api.Assertions.assertEquals;

import edu.wpi.first.wpilibj.AddressableLEDBuffer;
import edu.wpi.first.wpilibj.util.Color;
import org.junit.jupiter.api.Test;

/** Pins solid-color fill and brightness scaling for the Match red/green indicator. */
class LEDMatchShotColorTest {
  @Test
  void solidGreenAndRedFillEveryPixelAndRespectBrightness() {
    AddressableLEDBuffer buffer = new AddressableLEDBuffer(16);

    LED.renderSolidInto(buffer, LEDConstants.MATCH_SHOT_READY_COLOR, 100.0);
    for (int i = 0; i < buffer.getLength(); i++) {
      assertEquals(0, buffer.getRed(i));
      assertEquals(255, buffer.getGreen(i));
      assertEquals(0, buffer.getBlue(i));
    }

    LED.renderSolidInto(buffer, LEDConstants.MATCH_SHOT_BLOCKED_COLOR, 100.0);
    for (int i = 0; i < buffer.getLength(); i++) {
      assertEquals(255, buffer.getRed(i));
      assertEquals(0, buffer.getGreen(i));
      assertEquals(0, buffer.getBlue(i));
    }

    LED.renderSolidInto(buffer, LEDConstants.MATCH_SHOT_READY_COLOR, 50.0);
    for (int i = 0; i < buffer.getLength(); i++) {
      assertEquals(0, buffer.getRed(i));
      assertEquals(128, buffer.getGreen(i));
      assertEquals(0, buffer.getBlue(i));
    }

    LED.renderSolidInto(buffer, new Color(255, 0, 0), 0.0);
    for (int i = 0; i < buffer.getLength(); i++) {
      assertEquals(0, buffer.getRed(i));
      assertEquals(0, buffer.getGreen(i));
      assertEquals(0, buffer.getBlue(i));
    }
  }
}
