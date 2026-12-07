package org.firstinspires.ftc.teamcode.Subsystems;

import static org.firstinspires.ftc.teamcode.WattageLib.lib.killaUtils.clamp;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.teamcode.IronConstants;
import org.firstinspires.ftc.teamcode.RobotMain;

import java.util.Locale;

/**
 * Controls the left and right goBILDA RGB Indicator lights connected to PWM servo ports.
 *
 * <p>PWM color map (0.0 to 1.0):
 * <ul>
 *   <li>0.000 - 0.276: Off</li>
 *   <li>0.277: Red (mixes to Orange at 0.333, Yellow at 0.388, Sage at 0.444,
 *       Green at 0.500, Azure at 0.555, Blue at 0.611, Indigo at 0.666, Violet at 0.722)</li>
 *   <li>0.723 - 1.000: Pure White</li>
 * </ul>
 *
 * <p>Updates during both {@code init_loop()} (via {@link RobotMain#InitRunPeriodic()})
 * and active play (via {@link #periodic()}).
 */
@Configurable
public class RgbLights extends SubsystemBase {

    /** PWM position at or below which the indicator turns off. */
    public static final double OFF_MAX_POS = 0.276;
    /** Start of the color spectrum (Red). */
    public static final double RAINBOW_MIN_POS = Color.RED.position;
    /** End of the color spectrum (Violet); values above this switch to pure White. */
    public static final double RAINBOW_MAX_POS = Color.VIOLET.position;

    /** Named color presets matching the goBILDA RGB Indicator PWM chart. */
    public enum Color {
        OFF(0.000),
        RED(0.280),
        ORANGE(0.333),
        YELLOW(0.388),
        SAGE(0.444),
        GREEN(0.500),
        AZURE(0.555),
        BLUE(0.611),
        INDIGO(0.666),
        PURPLE(0.705),
        VIOLET(0.721),
        WHITE(1.000);

        /** Servo position (0.0 - 1.0) sent to produce this color. */
        public final double position;

        Color(double position) {
            this.position = position;
        }
    }

    /** Built-in animated or static light modes. */
    public enum Scene {
        /** Holds the selected left and right colors or raw 0.0 - 1.0 values. */
        SOLID,
        /** Flashes a chosen color on and off. */
        FLASH,
        /** Left and right alternate between Red and Blue. */
        POLICE,
        /** Smoothly flows through the rainbow range (0.277 to 0.722). */
        RAINBOW,
        /** Fast on/off strobe flash (default White). */
        STROBE,
        /** Pulses warmly between Red, Orange, and Yellow like a flame. */
        FIRE_PULSE,
        /** Alternates left and right between a chosen color and Off. */
        WIGWAG
    }

    // ---- Panels live-tunable settings (Panels -> RgbLights) ----

    /** Scene shown automatically while the robot is waiting in Init. */
    public static Scene INIT_SCENE = Scene.RAINBOW;

    /** Seconds per Red/Blue swap in {@link Scene#POLICE} (smaller = faster). */
    public static double POLICE_INTERVAL_S = 0.35;

    /** Seconds for one full rainbow sweep from 0.277 to 0.722 in {@link Scene#RAINBOW} (larger = slower). */
    public static double RAINBOW_CYCLE_S = 4.0;

    /** Phase offset (0.0 - 1.0 of a cycle) between left and right lights in {@link Scene#RAINBOW}. */
    public static double RAINBOW_LR_OFFSET = 0.00;

    /** Seconds per on/off toggle in {@link Scene#STROBE} (smaller = faster strobe). */
    public static double STROBE_INTERVAL_S = 0.06;

    /** Pulse speed in cycles/second for {@link Scene#FIRE_PULSE} (larger = faster flicker). */
    public static double FIRE_SPEED_HZ = 1.0;

    /** Seconds per on/off toggle in {@link Scene#FLASH} and timed alerts (smaller = faster blink). */
    public static double FLASH_INTERVAL_S = 0.18;

    /** Seconds per left/right swap in {@link Scene#WIGWAG} (smaller = faster). */
    public static double WIGWAG_INTERVAL_S = 0.25;

    /** Seconds into TeleOp before triggering the endgame warning flash (110s = 1 min 50 sec, 10s left). */
    public static double ENDGAME_FLASH_START_S = 110.0;

    /** How long (seconds) the endgame purple warning flashes. */
    public static double ENDGAME_FLASH_DURATION_S = 5.0;

    private final Servo leftLight;
    private final Servo rightLight;

    private Scene activeScene;
    private double solidLeftPos = Color.OFF.position;
    private double solidRightPos = Color.OFF.position;
    private Color flashColor = Color.PURPLE;
    private Color strobeColor = Color.WHITE;
    private Color wigwagColor = Color.YELLOW;

    private Color alertColor = null;
    private long alertEndNs = 0L;

    private long sceneStartNs;
    private long teleOpStartNs = 0L;
    private boolean endgameFlashTriggered = false;

    private double lastWrittenLeft = Double.NaN;
    private double lastWrittenRight = Double.NaN;
    private double currentLeftOut = Color.OFF.position;
    private double currentRightOut = Color.OFF.position;

    public RgbLights(OpMode opMode) {
        this(
                opMode.hardwareMap.get(Servo.class, IronConstants.LeftRgbServoName),
                opMode.hardwareMap.get(Servo.class, IronConstants.RightRgbServoName)
        );
    }

    public RgbLights(Servo leftLight, Servo rightLight) {
        this.leftLight = leftLight;
        this.rightLight = rightLight;
        this.sceneStartNs = System.nanoTime();
        this.activeScene = INIT_SCENE;
        periodic();
    }

    // ---- Direct Color & Raw Range Control ----

    /** Set both lights to the same solid named color. */
    public void setColor(Color color) {
        setColor(color, color);
    }

    /** Set the left and right lights to independent solid named colors. */
    public void setColor(Color leftColor, Color rightColor) {
        setRaw(leftColor.position, rightColor.position);
    }

    /** Set both lights to a raw PWM servo position in [0.0, 1.0]. */
    public void setRaw(double position) {
        setRaw(position, position);
    }

    /** Set the left and right lights to raw PWM servo positions in [0.0, 1.0]. */
    public void setRaw(double leftPosition, double rightPosition) {
        solidLeftPos = clamp(leftPosition, 0.0, 1.0);
        solidRightPos = clamp(rightPosition, 0.0, 1.0);
        activeScene = Scene.SOLID;
    }

    /** Turn both lights off. */
    public void off() {
        setColor(Color.OFF);
    }

    // ---- Scene & Alert Control ----

    /** Switch to an animated or solid light scene. */
    public void setScene(Scene scene) {
        if (activeScene != scene) {
            activeScene = scene;
            sceneStartNs = System.nanoTime();
        }
    }

    /** Continuously flash a color on and off until changed. */
    public void flashColor(Color color) {
        flashColor = color;
        activeScene = Scene.FLASH;
        sceneStartNs = System.nanoTime();
    }

    /**
     * Flash a color for {@code durationSeconds} as a temporary alert, then return
     * automatically to whatever color or scene is active underneath.
     */
    public void flashColorFor(Color color, double durationSeconds) {
        if (durationSeconds <= 0.0) {
            return;
        }
        alertColor = color;
        alertEndNs = System.nanoTime() + (long) (durationSeconds * 1.0e9);
    }

    /** Set the color used by {@link Scene#STROBE} (default White). */
    public void setStrobeColor(Color color) {
        strobeColor = color;
    }

    /** Set the color used by {@link Scene#WIGWAG} (default Yellow). */
    public void setWigwagColor(Color color) {
        wigwagColor = color;
    }

    /** Start (or restart) the TeleOp match clock for the 1:50 endgame purple flash. */
    public void startTeleOpMatchTimer() {
        teleOpStartNs = System.nanoTime();
        endgameFlashTriggered = false;
    }

    /** Stop the TeleOp match clock. */
    public void stopTeleOpMatchTimer() {
        teleOpStartNs = 0L;
        endgameFlashTriggered = false;
    }

    // ---- Getters ----

    public Scene getScene() {
        return activeScene;
    }

    public double getLeftPosition() {
        return currentLeftOut;
    }

    public double getRightPosition() {
        return currentRightOut;
    }

    // ---- SolversLib Commands ----

    /** Command to set both lights to a solid color. */
    public Command colorCmd(Color color) {
        return runOnce(() -> setColor(color));
    }

    /** Command to set left and right lights to independent solid colors. */
    public Command colorCmd(Color leftColor, Color rightColor) {
        return runOnce(() -> setColor(leftColor, rightColor));
    }

    /** Command to set both lights to a raw 0.0 - 1.0 servo value. */
    public Command rawCmd(double position) {
        return runOnce(() -> setRaw(position));
    }

    /** Command to set left and right lights to raw 0.0 - 1.0 servo values. */
    public Command rawCmd(double leftPosition, double rightPosition) {
        return runOnce(() -> setRaw(leftPosition, rightPosition));
    }

    /** Command to turn both lights off. */
    public Command offCmd() {
        return runOnce(this::off);
    }

    /** Command to switch to a light scene. */
    public Command sceneCmd(Scene scene) {
        return runOnce(() -> setScene(scene));
    }

    /** Command to start the Red/Blue alternating police light scene. */
    public Command policeCmd() {
        return sceneCmd(Scene.POLICE);
    }

    /** Command to start the smooth 0.277 - 0.722 rainbow flow scene. */
    public Command rainbowCmd() {
        return sceneCmd(Scene.RAINBOW);
    }

    /** Command to start the strobe scene using the current strobe color (default White). */
    public Command strobeCmd() {
        return sceneCmd(Scene.STROBE);
    }

    /** Command to start the strobe scene with a specific color. */
    public Command strobeCmd(Color color) {
        return runOnce(() -> {
            setStrobeColor(color);
            setScene(Scene.STROBE);
        });
    }

    /** Command to start the warm Red/Orange/Yellow fire pulsing scene. */
    public Command firePulseCmd() {
        return sceneCmd(Scene.FIRE_PULSE);
    }

    /** Command to start the alternating left/right wig-wag scene. */
    public Command wigwagCmd() {
        return sceneCmd(Scene.WIGWAG);
    }

    /** Command to start the alternating left/right wig-wag scene with a specific color. */
    public Command wigwagCmd(Color color) {
        return runOnce(() -> {
            setWigwagColor(color);
            setScene(Scene.WIGWAG);
        });
    }

    /** Command to continuously flash a color on and off. */
    public Command flashCmd(Color color) {
        return runOnce(() -> flashColor(color));
    }

    /** Command to flash a color for a set duration (seconds), then restore the previous state. */
    public Command flashForCmd(Color color, double durationSeconds) {
        return runOnce(() -> flashColorFor(color, durationSeconds));
    }

    // ---- Periodic Animation & Hardware Output ----

    @Override
    public void periodic() {
        long nowNs = System.nanoTime();

        if (teleOpStartNs > 0L && !endgameFlashTriggered) {
            double matchElapsedS = (nowNs - teleOpStartNs) / 1.0e9;
            if (matchElapsedS >= ENDGAME_FLASH_START_S) {
                endgameFlashTriggered = true;
                flashColorFor(Color.PURPLE, ENDGAME_FLASH_DURATION_S);
            }
        }

        double leftOut;
        double rightOut;

        if (alertColor != null && nowNs < alertEndNs) {
            double remainingS = (alertEndNs - nowNs) / 1.0e9;
            double stepS = Math.max(0.02, FLASH_INTERVAL_S);
            boolean on = ((int) (remainingS / stepS)) % 2 == 0;
            double pos = on ? alertColor.position : Color.OFF.position;
            leftOut = pos;
            rightOut = pos;
        } else {
            alertColor = null;
            double elapsedS = Math.max(0.0, (nowNs - sceneStartNs) / 1.0e9);

            switch (activeScene) {
                case SOLID:
                    leftOut = solidLeftPos;
                    rightOut = solidRightPos;
                    break;

                case FLASH: {
                    double stepS = Math.max(0.02, FLASH_INTERVAL_S);
                    boolean on = ((long) (elapsedS / stepS)) % 2 == 0;
                    double pos = on ? flashColor.position : Color.OFF.position;
                    leftOut = pos;
                    rightOut = pos;
                    break;
                }

                case POLICE: {
                    double stepS = Math.max(0.02, POLICE_INTERVAL_S);
                    boolean flip = ((long) (elapsedS / stepS)) % 2 == 0;
                    leftOut = flip ? Color.RED.position : Color.BLUE.position;
                    rightOut = flip ? Color.BLUE.position : Color.RED.position;
                    break;
                }

                case RAINBOW: {
                    double cycleS = Math.max(0.25, RAINBOW_CYCLE_S);
                    double phaseL = (elapsedS / cycleS) % 1.0;
                    double rawR = (phaseL + RAINBOW_LR_OFFSET) % 1.0;
                    double phaseR = rawR < 0.0 ? rawR + 1.0 : rawR;
                    double span = RAINBOW_MAX_POS - RAINBOW_MIN_POS;
                    leftOut = clamp(RAINBOW_MIN_POS + phaseL * span, RAINBOW_MIN_POS, RAINBOW_MAX_POS);
                    rightOut = clamp(RAINBOW_MIN_POS + phaseR * span, RAINBOW_MIN_POS, RAINBOW_MAX_POS);
                    break;
                }

                case STROBE: {
                    double stepS = Math.max(0.02, STROBE_INTERVAL_S);
                    boolean on = ((long) (elapsedS / stepS)) % 2 == 0;
                    double pos = on ? strobeColor.position : Color.OFF.position;
                    leftOut = pos;
                    rightOut = pos;
                    break;
                }

                case FIRE_PULSE: {
                    double w = 2.0 * Math.PI * Math.max(0.2, FIRE_SPEED_HZ);
                    double waveL = 0.5 + 0.35 * Math.sin(w * elapsedS) + 0.15 * Math.sin(2.7 * w * elapsedS);
                    double waveR = 0.5 + 0.35 * Math.sin(w * (elapsedS + 0.35))
                            + 0.15 * Math.sin(2.7 * w * (elapsedS + 0.35));
                    double fireMin = Color.RED.position;
                    double fireMax = Color.YELLOW.position;
                    leftOut = fireMin + clamp(waveL, 0.0, 1.0) * (fireMax - fireMin);
                    rightOut = fireMin + clamp(waveR, 0.0, 1.0) * (fireMax - fireMin);
                    break;
                }

                case WIGWAG: {
                    double stepS = Math.max(0.02, WIGWAG_INTERVAL_S);
                    boolean leftOn = ((long) (elapsedS / stepS)) % 2 == 0;
                    leftOut = leftOn ? wigwagColor.position : Color.OFF.position;
                    rightOut = leftOn ? Color.OFF.position : wigwagColor.position;
                    break;
                }

                default:
                    leftOut = Color.OFF.position;
                    rightOut = Color.OFF.position;
                    break;
            }
        }

        writeServos(leftOut, rightOut);

        if (RobotMain.DASHBOARD && RobotMain.DashTelemetry != null) {
            RobotMain.DashTelemetry.addData("RGB Scene",
                    alertColor != null ? ("ALERT " + alertColor.name()) : activeScene.name());
            RobotMain.DashTelemetry.addData("RGB PWM L/R",
                    String.format(Locale.US, "%.3f / %.3f", currentLeftOut, currentRightOut));
        }
    }

    private void writeServos(double leftOut, double rightOut) {
        currentLeftOut = clamp(leftOut, 0.0, 1.0);
        currentRightOut = clamp(rightOut, 0.0, 1.0);

        if (leftLight != null && (Double.isNaN(lastWrittenLeft) || Math.abs(currentLeftOut - lastWrittenLeft) > 1e-4)) {
            leftLight.setPosition(currentLeftOut);
            lastWrittenLeft = currentLeftOut;
        }
        if (rightLight != null && (Double.isNaN(lastWrittenRight) || Math.abs(currentRightOut - lastWrittenRight) > 1e-4)) {
            rightLight.setPosition(currentRightOut);
            lastWrittenRight = currentRightOut;
        }
    }
}
