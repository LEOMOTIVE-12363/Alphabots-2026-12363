package frc.robot.subsystems.LED;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.AddressableLEDBuffer;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.Drum.Drum;
import frc.robot.subsystems.Hood.Hood;
import frc.robot.subsystems.drive.Drive;
import frc.robot.util.BallFlowTracker;
import frc.robot.util.BallFlowTracker.FlowState;
import frc.robot.util.DashboardControls;
import frc.robot.util.MatchShotReadiness;
import java.util.function.Function;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * Addressable LED strip. In Demo mode, the Elastic "LED Pattern" chooser picks between the five
 * legacy effects and the five Day of the Dead themes; theme patterns render the theme gradient with
 * the independently chosen "LED Idle Effect". The selected style is independent of enable state and
 * mechanism activity. In Match mode, the strip and the CANdle onboard LEDs render solid green when
 * the current pose allows a calibrated HUB scoring shot or a ferry pass back to the alliance side
 * ({@link MatchShotReadiness}, debounced 0.25 s so color never chatters) and solid red otherwise,
 * leaving the saved Demo pattern/effect selections untouched so switching back to Demo restores
 * them. Global brightness comes from the "/Tuning/LED Brightness (%)" input. Pattern, idle effect,
 * and brightness are power-cycle persistent like the other Elastic settings.
 *
 * <p>All timing derives from the AdvantageKit log timestamp so replays reproduce the exact output;
 * in replay mode nothing is written to NetworkTables or the settings file.
 */
public class LED extends SubsystemBase {
  public static final LED mInstance = new LED();

  /** Settings-store key of the pattern chooser; its NT entry is "/SmartDashboard/LED Pattern". */
  public static final String PATTERN_SETTING_KEY = "/SmartDashboard/LED Pattern";

  /** Settings-store key of the idle-effect chooser; NT entry "/SmartDashboard/LED Idle Effect". */
  public static final String EFFECT_SETTING_KEY = "/SmartDashboard/LED Idle Effect";

  private static final int MAX_VALUE = 255;

  /**
   * Loops after boot during which no idle-effect recommendation is written: the restore writes to
   * the choosers' "selected" entries need a few loops to propagate through NT, and until they do
   * the restored theme must not be mistaken for an operator change (which would overwrite the
   * restored effect with the theme's recommendation).
   */
  private static final int BOOT_RECOMMENDATION_SUPPRESSION_LOOPS = 5;

  private final LoggedDashboardChooser<LEDPattern> patternChooser =
      new LoggedDashboardChooser<>("LED Pattern");
  private final LoggedDashboardChooser<IdleEffect> effectChooser =
      new LoggedDashboardChooser<>("LED Idle Effect");

  private final LEDIO io;
  private final AddressableLEDBuffer buffer = new AddressableLEDBuffer(LEDConstants.LENGTH_PIXELS);
  private final LEDLayout layout = LEDLayout.fromConstants();
  private final LEDSection[] sections = layout.sections();
  private final LEDPreview preview = new LEDPreview();

  /**
   * The CANdle onboard thumbnail: the shared render logic evaluated at eight normalized ball-path
   * positions (a single non-reversed BALL_PATH section, so onboard 0→7 is always intake→shooter —
   * independent of how the external strip happens to be wired). Ignored by the PWM driver and in
   * replay.
   */
  private final AddressableLEDBuffer onboardBuffer =
      new AddressableLEDBuffer(LEDConstants.ONBOARD_THUMBNAIL_PIXELS);

  private static final LEDSection[] ONBOARD_LOGICAL_SECTIONS = {
    new LEDSection(0, LEDConstants.ONBOARD_THUMBNAIL_PIXELS, false, LEDSection.Role.BALL_PATH)
  };

  private static final double MATCH_STATE_DEBOUNCE_SEC = 0.25;

  private LEDPattern lastPattern; // restore intent; baseline for spotting operator theme changes
  private int loopsSinceBoot;
  private boolean matchLedStateInitialized = false;
  private boolean matchDisplayedCanShoot = false;
  private boolean matchCandidateCanShoot = false;
  private double matchCandidateSinceSec = Double.NEGATIVE_INFINITY;
  private LEDTheme activeTheme;
  private LEDTheme previousTheme;
  private double themeTransitionStartSec;

  private LED() {
    io = LEDIO.create();

    patternChooser.addOption(LEDPattern.OFF.getDashboardName(), LEDPattern.OFF);
    patternChooser.addDefaultOption(
        LEDPattern.MARIGOLD_BRIDGE.getDashboardName(), LEDPattern.MARIGOLD_BRIDGE);
    for (LEDPattern pattern : LEDPattern.values()) {
      if (pattern != LEDPattern.OFF && pattern != LEDPattern.MARIGOLD_BRIDGE) {
        patternChooser.addOption(pattern.getDashboardName(), pattern);
      }
    }
    effectChooser.addDefaultOption(IdleEffect.SLOW_FLOW.getDashboardName(), IdleEffect.SLOW_FLOW);
    for (IdleEffect effect : IdleEffect.values()) {
      if (effect != IdleEffect.SLOW_FLOW) {
        effectChooser.addOption(effect.getDashboardName(), effect);
      }
    }

    restoreSavedPattern();
    restoreSavedEffect();
    activeTheme = lastPattern != null ? lastPattern.theme().orElse(null) : null;
  }

  /**
   * Re-selects the pattern saved by the previous run, exactly as if the operator had picked it on
   * the dashboard (writes the chooser's "selected" NT entry, which Elastic drives the same way),
   * and establishes the baseline used to spot operator theme changes later. An unknown saved name
   * (e.g. left over from an older build) is ignored, keeping the Marigold Bridge default.
   */
  private void restoreSavedPattern() {
    if (Logger.hasReplaySource()) {
      // No restore intent in replay; the first periodic adopts whatever the log replays.
      lastPattern = null;
      return;
    }
    lastPattern = LEDPattern.MARIGOLD_BRIDGE;
    String saved = DashboardControls.getSavedString(PATTERN_SETTING_KEY, null);
    if (saved == null) {
      return;
    }
    LEDPattern restored = LEDPattern.fromDashboardName(saved, null);
    if (restored != null) {
      selectOnChooser(PATTERN_SETTING_KEY, saved);
      lastPattern = restored;
      return;
    }
    System.err.println("[LED] Unknown saved pattern \"" + saved + "\"; keeping the default");
  }

  /**
   * Restores the saved idle effect like {@link #restoreSavedPattern()}. An unknown saved name falls
   * back to the restored theme's recommended effect — written to the chooser so the dashboard shows
   * what actually renders; a restored legacy pattern (no theme) keeps the chooser default.
   */
  private void restoreSavedEffect() {
    if (Logger.hasReplaySource()) {
      return;
    }
    String saved = DashboardControls.getSavedString(EFFECT_SETTING_KEY, null);
    if (saved == null) {
      return;
    }
    if (IdleEffect.fromDashboardName(saved, null) != null) {
      selectOnChooser(EFFECT_SETTING_KEY, saved);
      return;
    }
    System.err.println(
        "[LED] Unknown saved idle effect \"" + saved + "\"; using the theme's recommended effect");
    if (lastPattern != null) {
      lastPattern
          .theme()
          .ifPresent(
              theme ->
                  selectOnChooser(
                      EFFECT_SETTING_KEY, theme.getRecommendedEffect().getDashboardName()));
    }
  }

  /**
   * Advances through the five themes from the chooser's current value; legacy patterns start at
   * Marigold.
   */
  public void cycleTheme() {
    if (Logger.hasReplaySource()) {
      return;
    }
    LEDPattern[] cycle = {
      LEDPattern.MARIGOLD_BRIDGE,
      LEDPattern.FESTIVAL_NIGHT,
      LEDPattern.PAPEL_FIESTA,
      LEDPattern.ALEBRIJE_GLOW,
      LEDPattern.CANDLE_MEMORY
    };
    LEDPattern current = patternChooser.get();
    int next = 0;
    for (int i = 0; i < cycle.length; i++) {
      if (current == cycle[i]) {
        next = (i + 1) % cycle.length;
        break;
      }
    }
    selectOnChooser(PATTERN_SETTING_KEY, cycle[next].getDashboardName());
  }

  /**
   * Advances the idle effect only while a theme is selected; legacy patterns leave both choosers
   * alone.
   */
  public void cycleIdleEffect() {
    if (Logger.hasReplaySource()) {
      return;
    }
    LEDPattern pattern = patternChooser.get();
    if (pattern == null || pattern.theme().isEmpty()) {
      return;
    }
    IdleEffect[] cycle = IdleEffect.values();
    IdleEffect current = effectChooser.get();
    int next = 0;
    for (int i = 0; i < cycle.length; i++) {
      if (current == cycle[i]) {
        next = (i + 1) % cycle.length;
        break;
      }
    }
    selectOnChooser(EFFECT_SETTING_KEY, cycle[next].getDashboardName());
  }

  /** Writes a chooser's "selected" NT entry, the same way Elastic applies an operator pick. */
  private static void selectOnChooser(String settingKey, String dashboardName) {
    NetworkTableInstance.getDefault().getEntry(settingKey + "/selected").setString(dashboardName);
  }

  @Override
  public void periodic() {
    double now = Logger.getTimestamp() / 1e6;
    loopsSinceBoot++;

    io.recordHealthToLog();

    // Match mode: solid green/red zone-action indicator on the strip and onboard LEDs; the
    // saved Demo pattern/effect selections stay untouched so Demo restores them intact.
    if (!DashboardControls.isDemoMode()) {
      renderMatchShotMode(now);
      return;
    }
    matchLedStateInitialized = false;

    LEDPattern pattern = patternChooser.get();
    if (pattern == null) {
      pattern = LEDPattern.OFF;
    }
    recommendEffectOnThemeChange(pattern);

    IdleEffect effect = effectChooser.get();
    if (effect == null) {
      effect = IdleEffect.SLOW_FLOW;
    }
    double brightnessPercent = DashboardControls.getLedBrightnessPercent();

    DashboardControls.persistStringIfChanged(PATTERN_SETTING_KEY, pattern.getDashboardName());
    DashboardControls.persistStringIfChanged(EFFECT_SETTING_KEY, effect.getDashboardName());

    // Tracker state is retained for read-only diagnostics only; it never feeds the render path.
    boolean disabled = DriverStation.isDisabled();
    FlowState flowTarget = disabled ? FlowState.IDLE : BallFlowTracker.effectiveState();

    if (pattern.theme().isPresent()) {
      renderThemePattern(pattern.theme().get(), effect, now, brightnessPercent);
    } else {
      renderLegacyPattern(pattern, now, brightnessPercent);
    }
    // Onboard first so the driver plans with the current thumbnail when it sends the external
    // frame in the same call chain.
    io.writeOnboardBuffer(onboardBuffer);
    io.writeBuffer(buffer);

    publishStatus(pattern, effect, brightnessPercent, disabled, flowTarget);
    preview.update(pattern, effect, now);
  }

  /** Renders the Match-mode zone-action indicator (green = scoring shot or ferry pass zone). */
  private void renderMatchShotMode(double now) {
    MatchShotReadiness.Evaluation evaluation = evaluateMatchShot();
    boolean rawReady = evaluation.canShoot();

    if (!matchLedStateInitialized) {
      matchLedStateInitialized = true;
      matchDisplayedCanShoot = rawReady;
      matchCandidateCanShoot = rawReady;
      matchCandidateSinceSec = now;
    } else {
      if (rawReady != matchCandidateCanShoot) {
        matchCandidateCanShoot = rawReady;
        matchCandidateSinceSec = now;
      }
      if (matchCandidateCanShoot != matchDisplayedCanShoot
          && now - matchCandidateSinceSec >= MATCH_STATE_DEBOUNCE_SEC) {
        matchDisplayedCanShoot = matchCandidateCanShoot;
      }
    }

    boolean canShoot = matchDisplayedCanShoot;
    double brightnessPercent = DashboardControls.getLedBrightnessPercent();
    Color color =
        canShoot ? LEDConstants.MATCH_SHOT_READY_COLOR : LEDConstants.MATCH_SHOT_BLOCKED_COLOR;

    renderSolidInto(buffer, color, brightnessPercent);
    renderSolidInto(onboardBuffer, color, brightnessPercent);
    double scale = brightnessScale(brightnessPercent);
    int r = IdleEffects.to255(color.red * scale);
    int g = IdleEffects.to255(color.green * scale);
    int b = IdleEffects.to255(color.blue * scale);
    if (!io.writeSolidColor(r, g, b)) {
      io.writeOnboardBuffer(onboardBuffer);
      io.writeBuffer(buffer);
    }

    IdleEffect selectedEffect = effectChooser.get();
    if (selectedEffect == null) {
      selectedEffect = IdleEffect.SLOW_FLOW;
    }
    preview.update(LEDPattern.OFF, selectedEffect, now);
    publishMatchStatus(canShoot, rawReady, evaluation, brightnessPercent, selectedEffect);
  }

  private MatchShotReadiness.Evaluation evaluateMatchShot() {
    Drive drive = Drive.mInstance;
    Pose2d pose = drive != null ? drive.getPose() : null;
    ChassisSpeeds speeds = drive != null ? drive.getChassisSpeeds() : null;
    double linearSpeedMps =
        speeds != null
            ? Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond)
            : Double.POSITIVE_INFINITY;
    boolean isRedAlliance =
        DriverStation.getAlliance().isPresent()
            && DriverStation.getAlliance().get() == Alliance.Red;
    return MatchShotReadiness.evaluate(
        DriverStation.isEnabled(),
        isRedAlliance,
        pose,
        linearSpeedMps,
        Drum.mInstance.getVelocityRotPerSec(),
        Hood.mInstance.getPositionRot());
  }

  /** Fills a buffer with one solid logical RGB color, scaled once by global brightness. */
  static void renderSolidInto(AddressableLEDBuffer target, Color color, double brightnessPercent) {
    double scale = brightnessScale(brightnessPercent);
    int r = IdleEffects.to255(color.red * scale);
    int g = IdleEffects.to255(color.green * scale);
    int b = IdleEffects.to255(color.blue * scale);
    for (int i = 0; i < target.getLength(); i++) {
      target.setRGB(i, r, g, b);
    }
  }

  private void publishMatchStatus(
      boolean canShoot,
      boolean rawReady,
      MatchShotReadiness.Evaluation evaluation,
      double brightnessPercent,
      IdleEffect selectedEffect) {
    String effectiveState = brightnessPercent <= 0.0 ? "Off" : (canShoot ? "Green" : "Red");
    String blockReason = canShoot ? MatchShotReadiness.REASON_NONE : evaluation.blockReason();
    FlowState flowTarget =
        DriverStation.isDisabled() ? FlowState.IDLE : BallFlowTracker.effectiveState();

    if (!Logger.hasReplaySource()) {
      SmartDashboard.putString("LED Effective State", effectiveState);
      SmartDashboard.putBoolean("LED Shot Ready", canShoot);
      SmartDashboard.putString("LED Shot Blocked Reason", blockReason);
      SmartDashboard.putString(
          "LED Driver",
          hardwareLabel(
              LEDConstants.HARDWARE,
              LEDConstants.PWM_PORT,
              LEDConstants.CANDLE_CAN_ID,
              LEDConstants.CANDLE_CAN_BUS));
    }

    Logger.recordOutput("LED/Pattern", "MatchShot");
    Logger.recordOutput("LED/Theme", "");
    Logger.recordOutput("LED/IdleEffect", selectedEffect.toString());
    Logger.recordOutput("LED/FlowState", flowTarget.toString());
    Logger.recordOutput("LED/BrightnessPercent", brightnessPercent);
    Logger.recordOutput("LED/SectionLayout", layout.describe());
    Logger.recordOutput("LED/EffectiveState", effectiveState);
    Logger.recordOutput("LED/MatchShotReady", canShoot);
    Logger.recordOutput("LED/RawZoneActionReady", rawReady);
    Logger.recordOutput("LED/MatchShotBlockReason", blockReason);
    Logger.recordOutput("LED/MatchScoringShotAllowed", evaluation.scoringShotAllowed());
    Logger.recordOutput("LED/MatchFerryAllowed", evaluation.ferryAllowed());
    Logger.recordOutput("LED/MatchFerryDistanceMeters", evaluation.ferryTargetDistanceMeters());
    Logger.recordOutput("LED/MatchInAllianceZone", evaluation.inAllianceZone());
    Logger.recordOutput("LED/MatchDistanceToHubMeters", evaluation.distanceToHubMeters());
    Logger.recordOutput("LED/MatchTargetDrumRotps", evaluation.targetDrumRotps());
    Logger.recordOutput("LED/MatchFlywheelReady", evaluation.flywheelReady());
    Logger.recordOutput("LED/MatchHoodReady", evaluation.hoodReady());
    Logger.recordOutput("LED/MatchAimReady", evaluation.aimReady());
    Logger.recordOutput("LED/MatchChassisStopped", evaluation.chassisStopped());
  }

  /**
   * When the operator switches the pattern to a theme, pre-selects that theme's recommended idle
   * effect (the operator can override it afterwards). Suppressed for the first loops after boot so
   * a restored theme+effect pair survives: the boot restore never counts as an operator change.
   */
  private void recommendEffectOnThemeChange(LEDPattern pattern) {
    if (lastPattern == null) {
      // No restore ran (replay): adopt the first observation as the baseline.
      lastPattern = pattern;
      return;
    }
    if (loopsSinceBoot <= BOOT_RECOMMENDATION_SUPPRESSION_LOOPS) {
      return;
    }
    if (pattern == lastPattern) {
      return;
    }
    lastPattern = pattern;
    if (Logger.hasReplaySource()) {
      return;
    }
    pattern
        .theme()
        .ifPresent(
            theme ->
                selectOnChooser(
                    EFFECT_SETTING_KEY, theme.getRecommendedEffect().getDashboardName()));
  }

  /**
   * Renders a Day of the Dead theme into the external strip's physical sections and into the
   * onboard thumbnail's logical ball-path section — one shared code path, so theme, clock,
   * animation phase and brightness are identical on both (the onboard direction is fixed by its
   * non-reversed logical section and never depends on the external wiring).
   */
  private void renderThemePattern(
      LEDTheme theme, IdleEffect effect, double now, double brightnessPercent) {
    Function<Double, Color> themeColor = transitioningThemeColor(theme, now);
    renderThemeInto(buffer, sections, themeColor, effect, now, brightnessScale(brightnessPercent));
    renderThemeInto(
        onboardBuffer,
        ONBOARD_LOGICAL_SECTIONS,
        themeColor,
        effect,
        now,
        brightnessScale(brightnessPercent));
  }

  private static double brightnessScale(double brightnessPercent) {
    return brightnessPercent / 100.0;
  }

  /**
   * The shared theme render: idle effect (gradient × temporal envelope) per section over its
   * logical u, then global brightness as one final pass. The result is logical RGB; the physical
   * strip channel order is applied by the IO driver. Package-private static so tests can pin the
   * onboard logical rendering directly.
   */
  static void renderThemeInto(
      AddressableLEDBuffer target,
      LEDSection[] targetSections,
      Function<Double, Color> themeColor,
      IdleEffect effect,
      double now,
      double brightnessScale) {
    int length = target.getLength();
    if (brightnessScale <= 0.0) {
      for (int i = 0; i < length; i++) {
        target.setRGB(i, 0, 0, 0);
      }
      return;
    }
    // Pixels not covered by any section would otherwise keep stale colors from a previous frame.
    for (int i = 0; i < length; i++) {
      target.setRGB(i, 0, 0, 0);
    }
    for (LEDSection section : targetSections) {
      int start = Math.max(section.startPixel(), 0);
      int end = Math.min(section.startPixel() + section.lengthPixels(), length);
      for (int i = start; i < end; i++) {
        double u = section.uForPixel(i);
        Color color =
            IdleEffects.scale(
                IdleEffects.colorAt(effect, themeColor, u, now),
                IdleEffects.envelope(effect, u, now));
        target.setRGB(
            i,
            IdleEffects.to255(color.red),
            IdleEffects.to255(color.green),
            IdleEffects.to255(color.blue));
      }
    }
    // Global brightness applies once, at the very end. Skipped entirely at full brightness so the
    // 8-bit round trip cannot round a pixel down by one count. Physical color-order conversion
    // (WS2811 R/G swap) happens once more, inside each IO driver — see LEDIO.
    if (brightnessScale < 1.0) {
      for (int i = 0; i < length; i++) {
        Color color = IdleEffects.scale(target.getLED(i), brightnessScale);
        target.setRGB(
            i,
            IdleEffects.to255(color.red),
            IdleEffects.to255(color.green),
            IdleEffects.to255(color.blue));
      }
    }
  }

  /**
   * The active theme's gradient, RGB-crossfaded from the previous theme for {@link
   * LEDConstants#THEME_TRANSITION_SEC} after an operator theme switch (boot starts directly on the
   * restored theme, without a transition).
   */
  private Function<Double, Color> transitioningThemeColor(LEDTheme theme, double now) {
    if (theme != activeTheme) {
      previousTheme = activeTheme;
      activeTheme = theme;
      themeTransitionStartSec = now;
    }
    if (previousTheme == null) {
      return activeTheme::colorAt;
    }
    double blend = (now - themeTransitionStartSec) / LEDConstants.THEME_TRANSITION_SEC;
    if (blend >= 1.0) {
      previousTheme = null;
      return activeTheme::colorAt;
    }
    LEDTheme from = previousTheme;
    LEDTheme to = activeTheme;
    return u -> IdleEffects.lerp(from.colorAt(u), to.colorAt(u), blend);
  }

  /**
   * The five legacy effects with their original per-pattern math (including brightness applied to
   * the HSV value channel); they use their own pattern math rather than theme sections. Rendered
   * into the external buffer and the onboard thumbnail with the same math — the onboard shows the
   * same pattern at 8-pixel granularity.
   */
  private void renderLegacyPattern(LEDPattern pattern, double now, double brightnessPercent) {
    renderLegacyInto(buffer, pattern, now, brightnessPercent);
    renderLegacyInto(onboardBuffer, pattern, now, brightnessPercent);
  }

  /**
   * Package-private static sibling of {@link #renderLegacyPattern} for direct testing. The Chase
   * lap is defined by the configured external strip length (see {@link #renderLegacyInto(
   * AddressableLEDBuffer, LEDPattern, double, double, int)}), so a short target such as the onboard
   * thumbnail shares the external cycle instead of running its own much faster one.
   */
  static void renderLegacyInto(
      AddressableLEDBuffer target, LEDPattern pattern, double now, double brightnessPercent) {
    renderLegacyInto(target, pattern, now, brightnessPercent, LEDConstants.LENGTH_PIXELS);
  }

  /**
   * The legacy effects with their original per-pattern math. For Chase, one lap spans {@code
   * referenceLengthPixels + tail} and every target — the external strip AND the onboard thumbnail —
   * advances through that same lap with the same head position (third acceptance round, 2026-10-25:
   * per-target laps made the 8-px thumbnail cycle 14.7× faster than the 200-px strip, breaking the
   * shared-phase thumbnail contract). A target whose length equals the reference (the external
   * strip render, and the Elastic preview's full-length legacy buffer) keeps the exact original
   * per-pixel math; any other length (the thumbnail) renders at normalized u positions mapped onto
   * the reference lap, matching how the theme thumbnail samples the shared render — so the onboard
   * direction never depends on the external wiring either.
   */
  static void renderLegacyInto(
      AddressableLEDBuffer target,
      LEDPattern pattern,
      double now,
      double brightnessPercent,
      int referenceLengthPixels) {
    double scale = brightnessPercent / 100.0 * MAX_VALUE;
    int length = target.getLength();
    int referenceLength = Math.max(referenceLengthPixels, 1);

    switch (pattern) {
      case OFF -> {
        for (int i = 0; i < length; i++) {
          target.setHSV(i, 0, 0, 0);
        }
      }
      case SOLID -> {
        for (int i = 0; i < length; i++) {
          target.setHSV(i, LEDConstants.SOLID_HUE, MAX_VALUE, (int) scale);
        }
      }
      case RAINBOW -> {
        int offset = (int) Math.round(now / LEDConstants.RAINBOW_FULL_CYCLE_SEC * 180.0) % 180;
        for (int i = 0; i < length; i++) {
          target.setHSV(i, (i * 180 / length + offset) % 180, MAX_VALUE, (int) scale);
        }
      }
      case CHASE -> {
        // Comet with CHASE_TAIL_PIXELS fade trailing its head, wrapping around the reference lap.
        double lap = referenceLength + LEDConstants.CHASE_TAIL_PIXELS;
        double head = (now * LEDConstants.CHASE_SPEED_PIXELS_PER_SEC) % lap;
        boolean isReferenceRender = length == referenceLength;
        for (int i = 0; i < length; i++) {
          // Thumbnail u=1 must land on the external strip's actual final pixel
          // (referenceLength - 1): u × referenceLength pointed one pixel past the end, so the
          // thumbnail's last LED lit exactly when the strip had gone dark (fourth acceptance
          // round, 2026-10-26).
          double position =
              isReferenceRender
                  ? i
                  : normalizedThumbnailPosition(i, length) * (referenceLength - 1);
          double distanceBehindHead = head - position;
          int value = 0;
          if (distanceBehindHead >= 0 && distanceBehindHead < LEDConstants.CHASE_TAIL_PIXELS) {
            value = (int) (scale * (1.0 - distanceBehindHead / LEDConstants.CHASE_TAIL_PIXELS));
          }
          target.setHSV(i, LEDConstants.CHASE_HUE, MAX_VALUE, value);
        }
      }
      case BREATHE -> {
        int value =
            (int)
                (scale
                    * (0.5 - 0.5 * Math.cos(2 * Math.PI * now / LEDConstants.BREATHE_PERIOD_SEC)));
        for (int i = 0; i < length; i++) {
          target.setHSV(i, LEDConstants.BREATHE_HUE, MAX_VALUE, value);
        }
      }
      default -> {
        // Theme patterns never reach this method.
      }
    }
  }

  /**
   * Normalized [0, 1] position of pixel {@code i} in a non-reference-length target — the same
   * section-u convention the theme thumbnail uses ({@link LEDSection#uForPixel}: first pixel u=0,
   * last u=1).
   */
  private static double normalizedThumbnailPosition(int i, int length) {
    return length <= 1 ? 0.0 : (double) i / (length - 1);
  }

  /**
   * Publishes read-only display diagnostics for Elastic and logs the selected style and mechanism
   * state. These values never feed back into rendering. NT writes are skipped in replay.
   */
  private void publishStatus(
      LEDPattern pattern,
      IdleEffect effect,
      double brightnessPercent,
      boolean disabled,
      FlowState flowTarget) {
    String diagnostic = BallFlowTracker.diagnostic();
    String effectiveState;
    if (pattern == LEDPattern.OFF || brightnessPercent <= 0.0) {
      effectiveState = "Off";
    } else if (disabled) {
      effectiveState = "Disabled";
    } else if (diagnostic.contains("conflict")) {
      effectiveState = "Conflict";
    } else if (diagnostic.contains("local reverse")) {
      effectiveState = "LocalReverse";
    } else {
      effectiveState =
          switch (flowTarget) {
            case FORWARD -> "Forward";
            case REVERSE -> "Reverse";
            case IDLE -> "Idle";
          };
    }
    String direction =
        switch (flowTarget) {
          case FORWARD -> "Forward";
          case REVERSE -> "Reverse";
          case IDLE -> "None";
        };

    if (!Logger.hasReplaySource()) {
      SmartDashboard.putString("LED Effective State", effectiveState);
      SmartDashboard.putString("LED Flow Direction", direction);
      SmartDashboard.putString(
          "LED Driver",
          hardwareLabel(
              LEDConstants.HARDWARE,
              LEDConstants.PWM_PORT,
              LEDConstants.CANDLE_CAN_ID,
              LEDConstants.CANDLE_CAN_BUS));
    }

    Logger.recordOutput("LED/Pattern", pattern.toString());
    Logger.recordOutput("LED/Theme", pattern.theme().map(LEDTheme::toString).orElse(""));
    Logger.recordOutput("LED/IdleEffect", effect.toString());
    Logger.recordOutput("LED/FlowState", flowTarget.toString());
    Logger.recordOutput("LED/FlowDirection", direction);
    Logger.recordOutput("LED/BrightnessPercent", brightnessPercent);
    Logger.recordOutput("LED/SectionLayout", layout.describe());
    Logger.recordOutput("LED/BallFlowDiagnostic", diagnostic);
    Logger.recordOutput("LED/EffectiveState", effectiveState);
  }

  /**
   * Read-only label for the "LED Driver" dashboard widget: names the deployed driver scheme and the
   * wiring knobs it uses, so the operator can see at a glance which hardware the code expects (e.g.
   * before filling in or verifying the install parameters). Display only — switching stays a
   * code-constant change.
   */
  static String hardwareLabel(
      LEDConstants.Hardware hardware, int pwmPort, int candleCanId, String candleCanBus) {
    return switch (hardware) {
      case PWM -> "PWM (port " + pwmPort + ")";
      case CANDLE -> "CANdle (CAN " + candleCanId + ", bus " + candleCanBus + ")";
    };
  }
}
