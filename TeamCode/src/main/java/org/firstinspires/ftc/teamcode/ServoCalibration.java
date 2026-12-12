package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import static org.firstinspires.ftc.teamcode.RobotConfig.*;

/*
 * "Calibracion de Servos" - finds each servo's ZERO (the servo angle that matches the
 * mechanism's START pose) so that 0 deg in code = where the piece physically starts.
 * Servos have no position sensor, so this is done once by eye and written into RobotConfig.
 *
 * Nothing moves until you press A or X. Everything is in SERVO degrees (standard servos 0-300,
 * 150 = center; the 5-turn hood 0-1800, 900 = center; higher = clockwise seen from the horn).
 *
 *   A ............. power ALL servos at their current ZERO from RobotConfig (they jump there)
 *   X ............. power ONLY the selected entry at its ZERO
 *   LB / RB ....... select previous / next entry
 *   D-pad UP/DOWN . selected entry +1 / -1 deg (one step per press)
 *   D-pad RIGHT/LEFT  +5 / -5 deg
 *   B ............. ALL servos limp (no power)
 *
 * ENTRIES: arm_servo_1 | arm_servo_2 | TORRETA (turret_servo_1 + turret_servo_2) | hood_servo
 * TURRET: never moved past its cable limits (servo TURRET_MIN_SERVO_DEG..TURRET_MAX_SERVO_DEG).
 * TURRET (merged, 11 Dec 2026): both servos drive ONE gear, so they are ONE entry. Every command
 *   (power, step, release) goes to BOTH in the same loop, the same amount, the SAME direction and
 *   the SAME speed (force). It only works if BOTH are configured: one alone would fight the gear.
 * METHOD 1 (best, recommended for a new robot): loosen the horn screw or unpin the linkage,
 *   press A (every servo goes to its ZERO), put each mechanism in its start pose by
 *   hand and tighten the horn. Done: ZERO 150 = start pose. Nothing to edit.
 * METHOD 2 (already assembled): select an entry, press X, then use the D-pad, 1 deg at a time,
 *   until the mechanism sits exactly in its start pose without pushing. Write the number(s) shown
 *   into RobotConfig (the screen says which constant).
 *   Careful: X/A first JUMP to the configured ZERO. If the piece is far from it, use Method 1.
 *   Hood: HIGHER numbers turn it toward the frame (HOOD_DIRECTION = -1). Go 1 deg at a time.
 */
@TeleOp(name = "Calibracion de Servos", group = "Diagnostico")
public class ServoCalibration extends LinearOpMode {

    private static final double JOG_SPEED_DEG_S = 20; // strength: slow, gentle steps (same for every servo)

    /** One selectable entry: one servo, or the two turret servos that always move together. */
    private static final class Entry {
        final String label;
        final String[] names, constants;
        final double[] zeros;
        final DegreeServo[] servos;

        Entry(String label, String[] names, String[] constants, double[] zeros) {
            this.label = label;
            this.names = names;
            this.constants = constants;
            this.zeros = zeros;
            this.servos = new DegreeServo[names.length];
        }

        /** All of its servos exist (a pair is never driven with one missing). */
        boolean complete() {
            for (DegreeServo s : servos) if (s == null) return false;
            return true;
        }

        boolean powered() {
            for (DegreeServo s : servos) if (s == null || !s.isPowered()) return false;
            return true;
        }

        void holdZero() {
            if (!complete()) return;
            for (DegreeServo s : servos) s.holdZero();
        }

        /** Same step, same moment, for every servo of the entry. */
        void nudge(double deg) {
            if (!complete()) return;
            for (DegreeServo s : servos) s.nudge(deg);
        }

        void update(double dt) {
            if (!complete()) return;
            for (DegreeServo s : servos) if (s.isPowered()) s.update(dt);
        }

        void release() {
            for (DegreeServo s : servos) if (s != null) s.release();
        }
    }

    private final Entry[] entries = {
            new Entry(ARM_SERVO_1, new String[]{ARM_SERVO_1}, new String[]{"ARM_1_ZERO_DEG"},
                    new double[]{ARM_1_ZERO_DEG}),
            new Entry(ARM_SERVO_2, new String[]{ARM_SERVO_2}, new String[]{"ARM_2_ZERO_DEG"},
                    new double[]{ARM_2_ZERO_DEG}),
            new Entry("TORRETA (ambos servos)", new String[]{TURRET_SERVO_1, TURRET_SERVO_2},
                    new String[]{"TURRET_1_ZERO_DEG", "TURRET_2_ZERO_DEG"},
                    new double[]{TURRET_1_ZERO_DEG, TURRET_2_ZERO_DEG}),
            new Entry(HOOD_SERVO, new String[]{HOOD_SERVO}, new String[]{"HOOD_ZERO_DEG"},
                    new double[]{HOOD_ZERO_DEG}),
    };
    private static final int HOOD_ENTRY = 3;

    private int selected = 0;
    private boolean lastLb, lastRb, lastUp, lastDown, lastLeft, lastRight, lastA, lastX, lastB;

    @Override
    public void runOpMode() {
        for (Entry e : entries) {
            for (int i = 0; i < e.names.length; i++) {
                Servo s = hardwareMap.tryGet(Servo.class, e.names[i]);
                if (s == null) continue;
                double range = e.names[i].equals(HOOD_SERVO) ? HOOD_RANGE_DEG : DegreeServo.STANDARD_RANGE_DEG;
                // Direction +1 and limits = the servo's full range: here we work in raw servo degrees.
                // Turret: both servos get direction +1 and the same speed, so the same step turns
                // both the same way (TURRET_DIRECTION is the same for both servos in every program).
                boolean turret = e.names[i].equals(TURRET_SERVO_1) || e.names[i].equals(TURRET_SERVO_2);
                // Turret: never past its CABLE limits (servo TURRET_MIN..MAX_SERVO_DEG).
                double lo = turret ? TURRET_MIN_SERVO_DEG : 0, hi = turret ? TURRET_MAX_SERVO_DEG : range;
                e.servos[i] = new DegreeServo(s, e.names[i], range, e.zeros[i], +1, 1.0,
                        lo - e.zeros[i], hi - e.zeros[i], JOG_SPEED_DEG_S);
            }
        }
        // A step must never push one turret servo past its end while the other keeps going.
        DegreeServo.linkLimits(entries[2].servos[0], entries[2].servos[1]);

        new StatusLights(hardwareMap).show(StatusLights.RobotState.IDLE); // clear any leftover blink

        while (opModeInInit()) {
            telemetry.addLine("CALIBRACION DE SERVOS - nada se mueve hasta que presiones A o X.");
            showEntries();
            telemetry.update();
            sleep(50);
        }

        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive()) {
            double dt = Math.min(timer.seconds(), 0.1);
            timer.reset();

            if (gamepad1.right_bumper && !lastRb) selected = (selected + 1) % entries.length;
            if (gamepad1.left_bumper && !lastLb) selected = (selected + entries.length - 1) % entries.length;

            Entry sel = entries[selected];
            if (gamepad1.a && !lastA) for (Entry e : entries) e.holdZero();
            if (gamepad1.x && !lastX) sel.holdZero();
            if (gamepad1.b && !lastB) for (Entry e : entries) e.release();

            if (sel.powered()) {
                double step = 0;
                if (gamepad1.dpad_up && !lastUp) step = 1;
                if (gamepad1.dpad_down && !lastDown) step = -1;
                if (gamepad1.dpad_right && !lastRight) step = 5;
                if (gamepad1.dpad_left && !lastLeft) step = -5;
                if (step != 0) sel.nudge(step);
            }
            for (Entry e : entries) e.update(dt);

            lastLb = gamepad1.left_bumper;
            lastRb = gamepad1.right_bumper;
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;
            lastLeft = gamepad1.dpad_left;
            lastRight = gamepad1.dpad_right;
            lastA = gamepad1.a;
            lastX = gamepad1.x;
            lastB = gamepad1.b;

            telemetry.addLine("A: todos a CERO | X: solo el elegido | LB/RB: elegir | D-pad: +/-1, +/-5 | B: soltar");
            showEntries();
            if (sel.powered()) {
                telemetry.addLine("");
                telemetry.addLine(">> Si " + sel.label + " ya esta en su posicion de INICIO, escribe en RobotConfig:");
                for (int i = 0; i < sel.servos.length; i++) {
                    telemetry.addLine(String.format(">> %s = %.0f;", sel.constants[i], sel.servos[i].getServoAngleDeg()));
                }
                if (selected == 2) telemetry.addLine(">> TORRETA: los dos servos se mueven juntos, misma direccion y fuerza.");
                if (selected == HOOD_ENTRY) telemetry.addLine(">> HOOD: numeros MAS ALTOS = hacia el chasis. Paso a paso.");
            }
            telemetry.update();
        }
        for (Entry e : entries) e.release();
    }

    private void showEntries() {
        for (int k = 0; k < entries.length; k++) {
            Entry e = entries[k];
            String mark = k == selected ? "> " : "  ";
            if (!e.complete()) {
                StringBuilder why = new StringBuilder();
                for (int i = 0; i < e.names.length; i++) {
                    if (e.servos[i] == null) {
                        why.append(why.length() == 0 ? "" : "; ").append(DeviceCheck.whyNoServo(hardwareMap, e.names[i]));
                    }
                }
                telemetry.addLine(mark + e.label + ": " + why
                        + (e.names.length > 1 ? " (la torreta no se mueve con un solo servo)" : ""));
                continue;
            }
            StringBuilder angles = new StringBuilder();
            for (int i = 0; i < e.servos.length; i++) {
                DegreeServo s = e.servos[i];
                angles.append(i == 0 ? "" : " | ").append(e.names.length > 1 ? e.names[i] + " " : "")
                        .append(s.isPowered() ? String.format("%.0f grados", s.getServoAngleDeg()) : "suelto")
                        .append(String.format(" (CERO %.0f)", e.zeros[i]));
            }
            telemetry.addLine(mark + e.label + ": " + angles);
        }
    }
}
