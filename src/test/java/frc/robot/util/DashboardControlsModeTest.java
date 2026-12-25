package frc.robot.util;

import static frc.robot.util.DashboardControlsTestUtil.DRIVE;
import static frc.robot.util.DashboardControlsTestUtil.FLYWHEEL;
import static frc.robot.util.DashboardControlsTestUtil.TURN;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/** Verifies Demo vs Match gating of dashboard speed limits and power-cycle persistence of mode. */
class DashboardControlsModeTest {
  private static final double EPS = 1e-9;

  @TempDir Path tempDir;

  @BeforeEach
  void setUp() {
    DriverStationSim.resetData();
    DashboardControls.setSettingsFileForTest(
        new DashboardSettingsFile(tempDir.resolve("settings-" + System.nanoTime() + ".txt")));
    DashboardControls.setDemoMode(true);
    DashboardControlsTestUtil.resetDefaults();
    DashboardControlsTestUtil.refresh();
  }

  @AfterEach
  void tearDown() {
    DashboardControls.setDemoMode(true);
    DashboardControlsTestUtil.resetDefaults();
    DashboardControlsTestUtil.refresh();
    DashboardControls.setSettingsFileForTest(null);
    DriverStationSim.resetData();
  }

  @Test
  void demoModeByDefaultAndLimitsApply() {
    assertTrue(DashboardControls.isDemoMode());
    assertFalse(DashboardControls.isMatchMode());

    DashboardControlsTestUtil.set(DRIVE, 40.0);
    DashboardControlsTestUtil.set(TURN, 50.0);
    DashboardControlsTestUtil.set(FLYWHEEL, 25.0);

    assertEquals(0.4, DashboardControls.getDriveScale(), EPS);
    assertEquals(0.5, DashboardControls.getTurnScale(), EPS);
    assertEquals(0.25, DashboardControls.getFlywheelScale(), EPS);
    assertEquals(15.0, DashboardControls.applyFlywheelLimit(60.0), EPS);
  }

  @Test
  void matchModeBypassesAllDashboardSpeedLimits() {
    DashboardControlsTestUtil.set(DRIVE, 20.0);
    DashboardControlsTestUtil.set(TURN, 30.0);
    DashboardControlsTestUtil.set(FLYWHEEL, 10.0);
    assertEquals(0.2, DashboardControls.getDriveScale(), EPS);

    DashboardControls.setDemoMode(false);
    assertTrue(DashboardControls.isMatchMode());
    assertEquals(1.0, DashboardControls.getDriveScale(), EPS);
    assertEquals(1.0, DashboardControls.getTurnScale(), EPS);
    assertEquals(1.0, DashboardControls.getFlywheelScale(), EPS);
    assertEquals(60.0, DashboardControls.applyFlywheelLimit(60.0), EPS);

    ChassisSpeeds speeds = new ChassisSpeeds(2.0, -1.5, 3.0);
    ChassisSpeeds out = DashboardControls.applyDriveLimits(speeds);
    assertEquals(2.0, out.vxMetersPerSecond, EPS);
    assertEquals(-1.5, out.vyMetersPerSecond, EPS);
    assertEquals(3.0, out.omegaRadiansPerSecond, EPS);

    DashboardControls.setDemoMode(true);
    assertEquals(0.2, DashboardControls.getDriveScale(), EPS);
    assertEquals(0.1, DashboardControls.getFlywheelScale(), EPS);
  }

  @Test
  void modeSelectionPersistsAndRestoresAcrossPowerCycle() {
    Path file = tempDir.resolve("mode-persist.txt");
    DashboardSettingsFile store = new DashboardSettingsFile(file);
    DashboardControls.setSettingsFileForTest(store);

    DashboardControls.setDemoMode(false);
    DashboardControls.persistIfChanged();
    store.saveNow();

    // Fresh store + fresh boot restore -> still Match mode.
    DashboardControls.setDemoMode(true);
    DashboardControls.setSettingsFileForTest(new DashboardSettingsFile(file));
    DashboardControls.applySavedSettings();
    assertTrue(DashboardControls.isMatchMode());

    // Switch back to Demo and persist -> restores Demo.
    DashboardControls.setDemoMode(true);
    DashboardControls.persistIfChanged();
    DashboardControls.setSettingsFileForTest(null);
    DashboardControls.setSettingsFileForTest(
        new DashboardSettingsFile(tempDir.resolve("mode-persist2.txt")));
    store = new DashboardSettingsFile(file);
    store.updateString(DashboardControls.MODE_STORAGE_KEY, DashboardControls.MODE_DEMO);
    store.saveNow();

    DashboardControls.setSettingsFileForTest(new DashboardSettingsFile(file));
    DashboardControls.setDemoMode(false);
    DashboardControls.applySavedSettings();
    assertTrue(DashboardControls.isDemoMode());
  }
}
