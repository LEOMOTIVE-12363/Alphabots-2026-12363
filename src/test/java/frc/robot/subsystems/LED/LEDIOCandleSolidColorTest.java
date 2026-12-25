package frc.robot.subsystems.LED;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.signals.StripTypeValue;
import edu.wpi.first.wpilibj.AddressableLEDBuffer;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** Tests the Match solid-color whole-strip path (full 392-pixel coverage, keepalive, retry). */
class LEDIOCandleSolidColorTest {
  private static final class FakeTransport implements LEDIOCandle.Transport {
    final int[] device = new int[400];
    boolean failPaints = false;
    int paintCalls = 0;
    final List<int[]> ranges = new ArrayList<>();

    @Override
    public StatusCode configureStrip(StripTypeValue stripType) {
      return StatusCode.OK;
    }

    @Override
    public StatusCode clearAnimations() {
      return StatusCode.OK;
    }

    @Override
    public StatusCode paint(int startInclusive, int endInclusive, int red, int green, int blue) {
      paintCalls++;
      ranges.add(new int[] {startInclusive, endInclusive});
      if (failPaints) {
        return StatusCode.EcuIsNotPresent;
      }
      int packed = (red << 16) | (green << 8) | blue;
      for (int i = startInclusive; i <= endInclusive && i < device.length; i++) {
        if (i >= 0) {
          device[i] = packed;
        }
      }
      return StatusCode.OK;
    }
  }

  private FakeTransport fake;
  private double[] now;
  private LEDIOCandle candle;

  @BeforeEach
  void setUp() {
    fake = new FakeTransport();
    now = new double[] {100.0};
    candle = new LEDIOCandle(fake, LEDConstants.LENGTH_PIXELS, false, 0.05, 24, () -> now[0]);
    // Simulate leftover blue/purple theme colors on every device index (including tail >140).
    Arrays.fill(fake.device, 0x5636FF);
    fake.paintCalls = 0;
    fake.ranges.clear();
  }

  @Test
  void matchSolidPaintsOnboardAndEntireExternalRangeIncludingTailBeyond140() {
    boolean handled = candle.writeSolidColor(255, 0, 0);
    assertTrue(handled);
    assertEquals(2, fake.paintCalls, "whole solid display should be just 2 one-shot frames");
    assertEquals(0, fake.ranges.get(0)[0]);
    assertEquals(7, fake.ranges.get(0)[1]);
    assertEquals(8, fake.ranges.get(1)[0]);
    assertEquals(399, fake.ranges.get(1)[1], "external must extend to CANdle max index 399");
    for (int i = 0; i < 400; i++) {
      assertEquals(0xFF0000, fake.device[i], "pixel " + i + " must be pure red");
    }
  }

  @Test
  void steadySolidIsSilentUntilKeepaliveAndHealsDroppedPixel() {
    candle.writeSolidColor(0, 255, 0);
    fake.paintCalls = 0;

    // Same color within keepalive window: zero CAN traffic.
    now[0] += 0.05;
    candle.writeSolidColor(0, 255, 0);
    assertEquals(0, fake.paintCalls, "steady solid must not spam frames every loop");

    // Simulate a lost frame / glitch on hardware leaving index 250 blue while cache says green.
    fake.device[250] = 0x0000FF;
    now[0] += 0.21; // exceed 0.2 s keepalive interval
    candle.writeSolidColor(0, 255, 0);
    assertEquals(2, fake.paintCalls, "keepalive must re-send solid frames");
    assertEquals(0x00FF00, fake.device[250], "keepalive repaint heals dropped pixel");
  }

  @Test
  void failedPaintIsNeverConfirmedAndRetriesImmediatelyOnRecovery() {
    candle.writeSolidColor(0, 255, 0); // establish green baseline
    fake.paintCalls = 0;

    now[0] += 0.06; // pass min interval so the red attempt actually reaches transport
    fake.failPaints = true;
    candle.writeSolidColor(255, 0, 0); // fails -> must not update confirmed cache
    assertEquals(2, fake.paintCalls, "failed red attempt must reach transport");
    assertEquals(0x00FF00, fake.device[10], "failed red send must not paint red on device");

    // Recover only 0.01 s later (well inside 0.05 s interval): unconfirmed color must retry now.
    now[0] += 0.01;
    fake.failPaints = false;
    fake.paintCalls = 0;
    candle.writeSolidColor(255, 0, 0);
    assertEquals(2, fake.paintCalls, "failed color change must retry without waiting throttle");
    assertEquals(0xFF0000, fake.device[399]);
  }

  @Test
  void returningToBufferModeRepaintsDemoBufferWithoutStaleSolidCache() {
    candle.writeSolidColor(255, 0, 0);
    AddressableLEDBuffer blueBuf = new AddressableLEDBuffer(LEDConstants.LENGTH_PIXELS);
    for (int i = 0; i < blueBuf.getLength(); i++) {
      blueBuf.setRGB(i, 0, 0, 255);
    }
    candle.writeBuffer(blueBuf);
    // External logical pixel 0 maps to CANdle device index 8 (onboard 0..7 + 8 offset).
    assertEquals(0x0000FF, fake.device[8]);
    assertEquals(0x0000FF, fake.device[8 + LEDConstants.LENGTH_PIXELS - 1]);
  }
}
