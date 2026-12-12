package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Prism.Color;
import org.firstinspires.ftc.teamcode.Prism.Direction;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations;

import java.util.ArrayList;
import java.util.List;

import static org.firstinspires.ftc.teamcode.RobotConfig.*;

/*
 * StatusLights - GO EASY lighting (GTA VI / Vice City sunset + neon nightlife) on the goBILDA
 * Prism RGB LED Driver, following "GO EASY - Prism RGB LED implementation specification".
 *
 * Hardware configuration (Driver Hub): Control Hub -> I2C bus -> "goBILDA Prism RGB LED Driver"
 * named "prism". Uses ONLY the official driver in the Prism/ folder (verified 11 Dec 2026):
 * 10 layers (LayerHeight 0-9, higher draws on top, Color.TRANSPARENT = see-through), 8 artboards,
 * brightness 0-100, periods in ms, speeds 0-1, hues 0-360.
 *
 * HOW IT TALKS TO THE PRISM: a state's animations are sent only when the state CHANGES
 * (clearAllAnimations + one insertAndUpdateAnimation per layer). Nothing is sent while the state
 * is unchanged, nothing is written to the Prism's flash (no artboard saving), and a Prism that is
 * missing or stops answering can never stop the robot: errors are caught and retried at most
 * once per RETRY_S. The Prism animates on its own; the robot loop does no pixel work.
 *
 * SMOOTH FLOW (11 Dec 2026): the Prism's "Sine Wave" turned out to be a TIME effect (the whole
 * strip changes color together, like Pulse), so it is not used. Every color change is now a
 * gradient that TRAVELS along the LEDs, built from the Prism's Snakes: 10 colors blended step by
 * step from one palette color to the next and back (a seamless loop), packed with no gaps,
 * FLOW_PIXELS_PER_COLOR LEDs each. No effect changes the whole strip to one color at once, except
 * the orange out-of-range FLASH (asked for) and the steady solid states.
 *
 * STRIP: 36 LEDs, LED 1-18 = robot's LEFT side, LED 19-36 = RIGHT side (symmetric). "Positive"
 * = from LED 1 toward LED 36 (INCREASING_INDEX). Whole-robot effects flow positive on all 36.
 * Intake: LEDs 1-18 negative, 19-36 positive. Shooting: the reverse. (swapped after testing)
 *
 * STATES - ordered by PRIORITY (first = most important). Each program picks the highest one that
 * applies (TeleOps: chooseLights()). update() also holds a state at least MIN_HOLD_S before a
 * LOWER-priority one may replace it, so quick flickers (e.g. ready <-> shooting) don't strobe.
 *
 *   EMERGENCY_STOP       solid Vice Pink            BACK held: shooter + intake stopped
 *   CALIBRATING          white flow, slow           Pinpoint calibrating: DON'T move the robot
 *   TURRET_OUT_OF_RANGE  ORANGE BLINK               hive outside the turret's range: TURN THE ROBOT
 *   FAULT                steady red                 a sensor is missing / reporting a fault
 *   NO_SHOOT_ZONE        yellow <-> purple flow     too close to the aim target: shooter OFF
 *   SHOOTING             Neon Cruise, split, outward pollen being fed to the shooter
 *   READY_TO_SHOOT       solid cyan                 (spec: SHOOTER_READY) shooter at speed
 *   SPINNING_UP          orange flow                (spec: SHOOTER_SPINUP) shooter speeding up
 *   INTAKING             Neon Cruise, split, inward intake running
 *   TARGET_ALIGNED       solid violet               diagnostics programs: tag centered
 *   TARGET_VISIBLE       cyan flow                  diagnostics programs: tag seen
 *   AUTONOMOUS           Vice City Gradient flow    autonomous running
 *   DRIVING              Ocean Drive flow           TeleOp running, nothing else going on
 *   IDLE                 Vice City Afterglow flow   INIT / showcase (default)
 *
 * SETTINGS (RobotConfig): LEDS_ENABLED (false = LEDs off, nothing sent), LED_MATCH_SAFE (no moving
 * background animations, brightness capped), LED_BRIGHTNESS (start low, raise only if the supply
 * and rules allow), LED_STRIP_LENGTH (0 = keep the Prism's own setting).
 */
public class StatusLights {

    public enum RobotState {
        EMERGENCY_STOP,
        CALIBRATING,
        TURRET_OUT_OF_RANGE,
        FAULT,
        NO_SHOOT_ZONE,
        SHOOTING,
        READY_TO_SHOOT,
        SPINNING_UP,
        INTAKING,
        TARGET_ALIGNED,
        TARGET_VISIBLE,
        AUTONOMOUS,
        DRIVING,
        IDLE,
        ALLIANCE_BLUE,   // INIT: program is BLUE (blue <-> cyan flowing)
        ALLIANCE_RED     // INIT: program is RED (red <-> coral flowing)
    }

    // ---------------- GO EASY palette, SATURATED (11 Dec 2026) ----------------
    // The spec's colors had a "white" part (all three channels lit, e.g. orange 255,130,48), which
    // on these LEDs made orange look almost white. Each color here = the spec color with that white
    // part removed and scaled back to full: same hue, fully saturated. (spec hex in comments)
    public static final Color SUNSET      = new Color(255, 150, 0);   // #FFB347
    public static final Color CORAL       = new Color(255, 61, 0);    // #FF7043
    public static final Color VICE_PINK   = new Color(255, 0, 98);    // #FF3985
    public static final Color MAGENTA     = new Color(255, 0, 214);   // #D91BBA
    public static final Color VIOLET      = new Color(128, 0, 255);   // #7928CA
    public static final Color CYAN        = new Color(0, 236, 255);   // #20D9E8
    public static final Color WARM_ORANGE = new Color(255, 101, 0);   // #FF8230
    public static final Color DEEP_PURPLE = new Color(85, 0, 135);    // #640F96 (kept dark: background)
    // spec recipe colors that are not in the main palette (saturated the same way)
    private static final Color OCEAN_VIOLET = new Color(100, 0, 180);
    private static final Color OCEAN_PINK   = new Color(255, 0, 133);
    private static final Color SNAKE_ORANGE = new Color(255, 120, 0); // #FF9628
    private static final Color SNAKE_PINK   = new Color(255, 0, 119); // #FF288C
    private static final Color FAULT_RED    = new Color(255, 0, 0);
    private static final Color ALLIANCE_BLUE_C = new Color(0, 40, 255);
    private static final Color CAUTION_YELLOW = new Color(255, 200, 0); // no-shoot zone (not used elsewhere)
    private static final Color DIM_ORANGE   = new Color(90, 25, 0);
    private static final Color DIM_CYAN     = new Color(0, 50, 60);
    private static final Color DIM_WHITE    = new Color(40, 40, 40);

    // ---------------- Strip layout (11 Dec 2026) ----------------
    // Prism direction that moves light from LED 1 toward LED 36 ("positive"). The team saw LED 1 ->
    // LED 2 under Prism "Backward". Flip here if every flow runs the wrong way.
    public static final Direction INCREASING_INDEX = Direction.Backward;
    public static final int LEFT_FIRST = 0, LEFT_LAST = 17;    // LEDs 1-18 (indexes from 0)
    public static final int RIGHT_FIRST = 18, RIGHT_LAST = 35; // LEDs 19-36

    // ---------------- Flow tuning (TUNE on the real strip in "Prueba de LEDs") ----------------
    public static final int FLOW_COLORS = 10;              // Prism Snakes take up to 10 colors
    public static final int FLOW_PIXELS_PER_COLOR = 2;     // 10 x 2 = one color loop every 20 LEDs
    public static final float AFTERGLOW_SPEED = 0.35f;     // 0-1, Prism units
    public static final float OCEAN_SPEED = 0.30f;
    public static final float GRADIENT_SPEED = 0.25f;
    public static final float SPINUP_SPEED = 0.60f;
    public static final float CALIBRATING_SPEED = 0.20f;
    public static final float SNAKE_SPEED = 0.5f;          // Neon Cruise
    public static final float NO_SHOOT_SPEED = 0.6f;       // yellow/purple "caution" flow
    public static final int OUT_OF_RANGE_BLINK_MS = 400;   // orange on/off cycle (asked-for flash)

    public static final double MIN_HOLD_S = 0.25;          // debounce for lower-priority changes
    public static final double RETRY_S = 1.0;              // after an I2C error
    public static final int MATCH_SAFE_MAX_BRIGHTNESS = 50;
    public static final int PREVIEW_LED_COUNT = 6;         // if the Prism's strip length can't be read

    private final GoBildaPrismDriver prism;
    private RobotState current = null;       // successfully shown
    private final ElapsedTime shownFor = new ElapsedTime();
    private final ElapsedTime sinceError = new ElapsedTime();
    private boolean hadError = false;
    private int brightness = LED_BRIGHTNESS;
    private float speedScale = 1.0f;
    private int ledCount = PREVIEW_LED_COUNT;
    private String lastError = "";

    public StatusLights(HardwareMap hardwareMap) {
        prism = hardwareMap.tryGet(GoBildaPrismDriver.class, "prism");
        if (prism == null) return;
        try {
            prism.clearAllAnimations(); // remove the boot animation; with LEDS_ENABLED false: stays off
            if (LED_STRIP_LENGTH > 0) prism.setStripLength(LED_STRIP_LENGTH);
            int n = LED_STRIP_LENGTH > 0 ? LED_STRIP_LENGTH : prism.getNumberOfLEDs();
            if (n > 0) ledCount = n;
        } catch (RuntimeException e) {
            hadError = true;
            lastError = e.getClass().getSimpleName();
            sinceError.reset();
        }
    }

    // =====================================================================================
    // Diagnostics
    // =====================================================================================
    public boolean isConnected() {
        return prism != null;
    }

    /**
     * True only if the Prism actually ANSWERS over I2C (isConnected() only means "prism" is in
     * the configuration). A Prism that is unplugged, on another bus or wired through its PWM
     * port reads back all zeros here.
     */
    public boolean isResponding() {
        if (prism == null) return false;
        try {
            int[] fw = prism.getFirmwareVersion();
            return prism.getDeviceID() != 0 || fw[0] != 0 || fw[1] != 0 || fw[2] != 0;
        } catch (RuntimeException e) {
            return false;
        }
    }

    /** Number of LEDs the Prism thinks it drives (strip length setting), or -1 if unreadable. */
    public int getNumberOfLEDs() {
        if (prism == null) return -1;
        try {
            return prism.getNumberOfLEDs();
        } catch (RuntimeException e) {
            return -1;
        }
    }

    /** One-line Spanish diagnosis for telemetry. */
    public String diagnostics() {
        if (prism == null) return "'prism' no esta en la configuracion";
        if (!isResponding()) return "configurado pero NO RESPONDE por I2C: revisa cable I2C y el bus";
        try {
            return "responde: ID " + prism.getDeviceID() + ", firmware " + prism.getFirmwareVersionString()
                    + ", LEDs " + getNumberOfLEDs() + (LEDS_ENABLED ? "" : " (LEDS_ENABLED = false: apagados)")
                    + (hadError ? " | ultimo error I2C: " + lastError : "");
        } catch (RuntimeException e) {
            return "responde";
        }
    }

    public RobotState getState() {
        return current;
    }

    // =====================================================================================
    // Showing states
    // =====================================================================================
    /** Show a state NOW (one-off calls: INIT, end of program). Nothing is sent if already showing. */
    public void show(RobotState state) {
        if (state == null || state == current) return;
        apply(state);
    }

    /**
     * For loops: like show(), but a LOWER-priority state only replaces the current one after it
     * has been shown MIN_HOLD_S (debounce). Higher priority always goes through at once.
     */
    public void update(RobotState desired) {
        if (desired == null || desired == current) return;
        if (current != null && desired.ordinal() > current.ordinal() && shownFor.seconds() < MIN_HOLD_S) return;
        apply(desired);
    }

    /** Re-send the current state (after changing brightness or speed in "Prueba de LEDs"). */
    public void refresh() {
        RobotState s = current;
        current = null;
        if (s != null) apply(s);
    }

    public void setBrightness(int percent) {
        brightness = Math.max(0, Math.min(100, percent));
    }

    public int getBrightness() {
        return effectiveBrightness();
    }

    /** Multiplies every animation speed (0.2-2.0), for tuning in "Prueba de LEDs". */
    public void setSpeedScale(float scale) {
        speedScale = (float) Range.clip(scale, 0.2, 2.0);
    }

    public float getSpeedScale() {
        return speedScale;
    }

    public int getLedCount() {
        return ledCount;
    }

    private void apply(RobotState state) {
        if (prism == null || !LEDS_ENABLED) {
            current = state;      // nothing to light: remember it for telemetry only
            shownFor.reset();
            return;
        }
        if (hadError && sinceError.seconds() < RETRY_S) return; // rate-limited retry
        try {
            prism.clearAllAnimations();
            List<PrismAnimations.AnimationBase> layers = layersFor(state);
            GoBildaPrismDriver.LayerHeight[] heights = GoBildaPrismDriver.LayerHeight.values();
            for (int i = 0; i < layers.size() && i < 10; i++) {
                PrismAnimations.AnimationBase a = layers.get(i);
                a.setBrightness(effectiveBrightness());
                if (!prism.insertAndUpdateAnimation(heights[i], a)) throw new IllegalStateException("insert");
            }
            current = state;      // only marked shown after every layer was sent
            shownFor.reset();
            hadError = false;
        } catch (RuntimeException e) {
            hadError = true;
            lastError = e.getClass().getSimpleName();
            sinceError.reset();
        }
    }

    private int effectiveBrightness() {
        return LED_MATCH_SAFE ? Math.min(brightness, MATCH_SAFE_MAX_BRIGHTNESS) : brightness;
    }

    private float speed(float s) {
        return (float) Range.clip(s * speedScale, 0.0, 1.0);
    }

    // =====================================================================================
    // GO EASY recipes (spec section 4), native Prism animations only
    // =====================================================================================
    private List<PrismAnimations.AnimationBase> layersFor(RobotState state) {
        List<PrismAnimations.AnimationBase> l = new ArrayList<>();
        boolean background = state == RobotState.IDLE || state == RobotState.DRIVING
                || state == RobotState.AUTONOMOUS;
        if (LED_MATCH_SAFE && background) {          // match-safe: calm, no moving background
            l.add(new PrismAnimations.Solid(DEEP_PURPLE));
            return l;
        }
        switch (state) {
            case EMERGENCY_STOP:
                l.add(new PrismAnimations.Solid(VICE_PINK));
                break;
            case CALIBRATING:
                l.add(flowAll(CALIBRATING_SPEED, Color.WHITE, DIM_WHITE));
                break;
            case ALLIANCE_BLUE:
                l.add(flowAll(AFTERGLOW_SPEED, ALLIANCE_BLUE_C, CYAN));
                break;
            case ALLIANCE_RED:
                l.add(flowAll(AFTERGLOW_SPEED, FAULT_RED, CORAL));
                break;
            case TURRET_OUT_OF_RANGE:                // turn the robot: hive outside turret range
                l.add(new PrismAnimations.Blink(WARM_ORANGE, Color.TRANSPARENT,
                        OUT_OF_RANGE_BLINK_MS, OUT_OF_RANGE_BLINK_MS / 2));
                break;
            case FAULT:
                l.add(new PrismAnimations.Solid(FAULT_RED)); // steady, no rapid flashing
                break;
            case NO_SHOOT_ZONE:                      // too close to the target: shooter suppressed
                l.add(flowAll(NO_SHOOT_SPEED, CAUTION_YELLOW, DEEP_PURPLE));
                break;
            case SHOOTING:
                l.addAll(neonCruise(false));         // outward
                break;
            case READY_TO_SHOOT:
                l.add(new PrismAnimations.Solid(CYAN));
                break;
            case SPINNING_UP:
                l.add(flowAll(SPINUP_SPEED, WARM_ORANGE, DIM_ORANGE));
                break;
            case INTAKING:
                l.addAll(neonCruise(true));          // inward
                break;
            case TARGET_ALIGNED:
                l.add(new PrismAnimations.Solid(VIOLET));
                break;
            case TARGET_VISIBLE:
                l.add(flowAll(0.4f, CYAN, DIM_CYAN));
                break;
            case AUTONOMOUS:                         // D. Vice City Gradient (spec's custom loop)
                l.add(flowAll(GRADIENT_SPEED, SUNSET, CORAL, VICE_PINK, MAGENTA, VIOLET, VICE_PINK));
                break;
            case DRIVING:                            // B. Ocean Drive: violet <-> cyan, pink accent
                l.add(flowAll(OCEAN_SPEED, OCEAN_VIOLET, CYAN, OCEAN_VIOLET, OCEAN_PINK));
                break;
            case IDLE:
            default:                                 // A. Vice City Afterglow: magenta <-> orange
                l.add(flowAll(AFTERGLOW_SPEED, MAGENTA, WARM_ORANGE));
                break;
        }
        return l;
    }

    /** A gradient through the key colors (looping back to the first) flowing + on all 36 LEDs. */
    private PrismAnimations.AnimationBase flowAll(float spd, Color... keys) {
        return flow(keys, INCREASING_INDEX, 0, 255, spd);
    }

    /**
     * Smooth traveling gradient: FLOW_COLORS colors blended (eased) from each key color to the next,
     * the last one back to the first, so the loop has no seam. Built from Snakes with no spacing.
     */
    private PrismAnimations.AnimationBase flow(Color[] keys, Direction dir, int first, int last, float spd) {
        Color[] c = new Color[FLOW_COLORS];
        for (int k = 0; k < FLOW_COLORS; k++) {
            double pos = (double) k * keys.length / FLOW_COLORS;
            int i = (int) Math.floor(pos);
            double f = pos - i;
            f = (1 - Math.cos(Math.PI * f)) / 2;          // ease in/out: no visible steps at the keys
            c[k] = lerp(keys[i % keys.length], keys[(i + 1) % keys.length], f);
        }
        PrismAnimations.Snakes s = new PrismAnimations.Snakes(FLOW_PIXELS_PER_COLOR, 0, 0,
                Color.TRANSPARENT, speed(spd), dir, c);
        s.setIndexes(first, last);
        return s;
    }

    private static Color lerp(Color a, Color b, double f) {
        return new Color((int) Math.round(a.red + (b.red - a.red) * f),
                (int) Math.round(a.green + (b.green - a.green) * f),
                (int) Math.round(a.blue + (b.blue - a.blue) * f));
    }

    private static Direction opposite(Direction d) {
        return d == Direction.Forward ? Direction.Backward : Direction.Forward;
    }

    /**
     * C. Neon Cruise, split by the middle: three snakes (orange, pink, cyan) on deep purple on each
     * side. Intake: LEDs 1-18 negative, 19-36 positive. Shooting: the reverse (swapped after testing).
     * Each snake takes ~65 % of its third of a side (18 LEDs -> 4 lit + 2 gap).
     */
    private List<PrismAnimations.AnimationBase> neonCruise(boolean inward) {
        int side = RIGHT_LAST - RIGHT_FIRST + 1;
        int segment = Math.max(2, side / 3);
        int snake = Math.max(1, (int) Math.round(segment * 0.65));
        int gap = Math.max(1, segment - snake);
        // Swapped 11 Dec 2026 (seen on the robot): intake = LEDs 1-18 NEGATIVE, 19-36 positive;
        // shooting = 1-18 positive, 19-36 negative.
        Direction leftDir = inward ? opposite(INCREASING_INDEX) : INCREASING_INDEX;
        List<PrismAnimations.AnimationBase> l = new ArrayList<>();
        PrismAnimations.Snakes left = new PrismAnimations.Snakes(snake, gap, gap, DEEP_PURPLE,
                speed(SNAKE_SPEED), leftDir, SNAKE_ORANGE, SNAKE_PINK, CYAN);
        left.setIndexes(LEFT_FIRST, LEFT_LAST);
        PrismAnimations.Snakes right = new PrismAnimations.Snakes(snake, gap, gap, DEEP_PURPLE,
                speed(SNAKE_SPEED), opposite(leftDir), SNAKE_ORANGE, SNAKE_PINK, CYAN);
        right.setIndexes(RIGHT_FIRST, RIGHT_LAST);
        l.add(left);
        l.add(right);
        return l;
    }

    // =====================================================================================
    // Light-bar color (PlayStation controllers) and telemetry text
    // =====================================================================================
    /** Main color of each state, used to mirror the robot LEDs on the PlayStation light bar. */
    public static Color colorFor(RobotState state) {
        if (state == null) return MAGENTA;
        switch (state) {
            case EMERGENCY_STOP:      return VICE_PINK;
            case CALIBRATING:         return Color.WHITE;
            case ALLIANCE_BLUE:       return ALLIANCE_BLUE_C;
            case ALLIANCE_RED:        return FAULT_RED;
            case TURRET_OUT_OF_RANGE: return WARM_ORANGE;
            case FAULT:               return FAULT_RED;
            case NO_SHOOT_ZONE:       return CAUTION_YELLOW;
            case SHOOTING:            return SNAKE_PINK;
            case READY_TO_SHOOT:      return CYAN;
            case SPINNING_UP:         return WARM_ORANGE;
            case INTAKING:            return SNAKE_ORANGE;
            case TARGET_ALIGNED:      return VIOLET;
            case TARGET_VISIBLE:      return CYAN;
            case AUTONOMOUS:          return CORAL;
            case DRIVING:             return OCEAN_VIOLET;
            case IDLE:
            default:                  return MAGENTA;
        }
    }

    /** Short Spanish description for telemetry. */
    public static String describe(RobotState state) {
        if (state == null) return "-";
        switch (state) {
            case EMERGENCY_STOP:      return "ROSA fijo - paro (BACK)";
            case CALIBRATING:         return "BLANCO fluyendo - calibrando, no mover";
            case ALLIANCE_BLUE:       return "AZUL/CIAN fluyendo - INIT, programa AZUL";
            case ALLIANCE_RED:        return "ROJO/CORAL fluyendo - INIT, programa ROJO";
            case TURRET_OUT_OF_RANGE: return "NARANJA PARPADEO - hive fuera del alcance de la torreta: GIRA EL ROBOT";
            case FAULT:               return "ROJO fijo - falla de sensor";
            case NO_SHOOT_ZONE:       return "AMARILLO/MORADO fluyendo - demasiado cerca del objetivo: shooter apagado";
            case SHOOTING:            return "Neon Cruise hacia afuera (dividido) - disparando";
            case READY_TO_SHOOT:      return "CIAN fijo - shooter listo";
            case SPINNING_UP:         return "NARANJA fluyendo - acelerando shooter";
            case INTAKING:            return "Neon Cruise hacia adentro (dividido) - intake";
            case TARGET_ALIGNED:      return "VIOLETA fijo - tag centrado (diagnostico)";
            case TARGET_VISIBLE:      return "CIAN fluyendo - tag visible (diagnostico)";
            case AUTONOMOUS:          return "Vice City Gradient - autonomo";
            case DRIVING:             return "Ocean Drive - manejando";
            case IDLE:
            default:                  return "Vice City Afterglow - listo";
        }
    }
}
