package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import static org.firstinspires.ftc.teamcode.RobotConfig.*;

/*
 * "Final Biobuzz Dec11 Auto" (was "Auto: Estacionar") - match autonomous #1.
 *
 *   Start: back against our alliance wall, front into the field, on the audience side of our
 *   parking (loading) zone, wheels touching the zone's tape. The zone is on the robot's LEFT.
 *   1. Drive FORWARD a little (LEAVE points).
 *   2. Strafe to the robot's LEFT into the parking zone (PARK points).
 *   The robot keeps its heading the whole time (it never turns).
 *
 * HOW IT MEASURES DISTANCE
 *   Normally with the goBILDA Pinpoint (odometry pods): it drives to each point and corrects
 *   itself. If the Pinpoint is missing or reports a fault, it falls back to the WHEEL ENCODERS
 *   (less accurate: mecanum wheels slip when strafing). The INIT screen says which one it will use.
 *
 * IN INIT (gamepad 1, before PLAY)
 *   X / B ............... alliance BLUE / RED. Tells the TeleOp where the robot is on the field
 *                         (turret aims at the hive by odometry when no tag is in view).
 *   D-pad LEFT / RIGHT .. park to the robot's LEFT or RIGHT (default LEFT, 11 Dec 2026)
 *   D-pad UP / DOWN ..... start delay +1 s / -1 s (0-15 s), to stay out of a partner's way
 *
 * Servos go to their ZERO in INIT, as in every program of this robot. At PLAY the ramp goes
 * to its match resting position P1 (ArmControl).
 */
// Named for the 11 Dec 2026 build. OpMode names must be unique in the SDK, so the TeleOp is
// "Final Biobuzz Dec11" and this one adds "Auto".
public abstract class AutoPark extends LinearOpMode {

    /** BLUE or RED: fixed by the program ("Final Biobuzz Dec 11 Auto Minimal BLUE" / "... RED"). */
    protected abstract TagVision.Alliance programAlliance();


    // =====================================================================================
    // >>>>>>>>>>>>>>>>>>>>>>  PATH DISTANCES - PRELIMINARY, TUNE HERE  <<<<<<<<<<<<<<<<<<<<<<
    // Team values of 11 Dec 2026, still to be confirmed on the field. Inches (1 in = 2.54 cm).
    // =====================================================================================
    public static final double FORWARD_IN = 1;       // STEP 1: forward, off the wall (11 Dec 2026: ~1 in)
    public static final double STRAFE_IN = 7;        // STEP 2: sideways, robot's LEFT, into parking (11 Dec 2026: ~7 in)
    // =====================================================================================

    // ---------------- Motion ----------------
    public static final double MAX_POWER = 0.40;     // top speed while driving to a point
    public static final double MIN_POWER = 0.10;     // least power while still far (overcomes friction)
    public static final double ACCEL_PER_S = 1.5;    // power ramp
    public static final double KP_DIST = 0.04;       // power per inch of error
    public static final double KP_HEADING = 0.015;   // turn power per degree of heading error
    public static final double DONE_DIST_IN = 0.75;  // close enough
    public static final double DONE_HEADING_DEG = 2.0;
    public static final double SETTLE_S = 0.25;      // must stay "close enough" this long
    public static final double STEP_TIMEOUT_S = 4.0; // a step never lasts longer than this

    // ---------------- Wheel-encoder fallback (only if the Pinpoint fails) ----------------
    // SWYFT Drive V2 (unmodified): SWYFT Spike motor, 28 counts/motor rev, 12.7:1 gearbox
    // -> 28 x 12.7 = 355.6 counts per wheel turn. Wheel: 110 mm (the kit's main version;
    // the kit also comes with 86 mm wheels - if yours are 86 mm, change it here).
    public static final double TICKS_PER_REV = 28 * 12.7;
    public static final double WHEEL_DIAMETER_MM = 110;
    public static final double STRAFE_CORRECTION = 1.15; // mecanum strafes shorter than the wheels turn
    private static final double TICKS_PER_IN = TICKS_PER_REV / (Math.PI * WHEEL_DIAMETER_MM / 25.4);

    private DcMotorEx fl, bl, fr, br;
    private Odometry odometry;
    private StatusLights lights;
    private final double[] power = new double[4];
    private int parkSign = +1;    // Pinpoint: +Y is LEFT, so LEFT = +1 (default since 11 Dec 2026)
    private ArmControl arm;       // null unless both ramp servos exist
    private TagVision.Alliance alliance = TagVision.Alliance.ANY;
    private int startDelayS = 0;
    private String step = "";

    @Override
    public void runOpMode() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        fl = motor(FRONT_LEFT, FRONT_LEFT_DIR);
        bl = motor(BACK_LEFT, BACK_LEFT_DIR);
        fr = motor(FRONT_RIGHT, FRONT_RIGHT_DIR);
        br = motor(BACK_RIGHT, BACK_RIGHT_DIR);
        lights = new StatusLights(hardwareMap);
        holdServosAtZero();

        odometry = new Odometry(hardwareMap); // zeroes + calibrates: robot must be STILL
        lights.show(StatusLights.RobotState.CALIBRATING);

        boolean lastL = false, lastR = false, lastU = false, lastD = false;
        alliance = programAlliance();
        while (opModeInInit()) {
            odometry.update();
            if (gamepad1.dpad_left && !lastL) parkSign = +1;
            if (gamepad1.dpad_right && !lastR) parkSign = -1;
            if (gamepad1.dpad_up && !lastU) startDelayS = Math.min(15, startDelayS + 1);
            if (gamepad1.dpad_down && !lastD) startDelayS = Math.max(0, startDelayS - 1);
            lastL = gamepad1.dpad_left; lastR = gamepad1.dpad_right;
            lastU = gamepad1.dpad_up; lastD = gamepad1.dpad_down;

            lights.show(odometryReady() ? (alliance == TagVision.Alliance.RED ? StatusLights.RobotState.ALLIANCE_RED : StatusLights.RobotState.ALLIANCE_BLUE)
                    : odometry.getHealth() == Odometry.Health.CALIBRATING
                    ? StatusLights.RobotState.CALIBRATING : StatusLights.RobotState.FAULT);

            telemetry.addLine("AUTO: ESTACIONAR - robot quieto en INIT");
            telemetry.addData("ALIANZA", ">>> %s <<< (la decide el programa)", alliance == TagVision.Alliance.RED ? "ROJA" : "AZUL");
            telemetry.addData("Estacionar hacia", (parkSign < 0 ? "DERECHA" : "IZQUIERDA") + "  (D-pad izq/der)");
            telemetry.addData("Espera al inicio", startDelayS + " s  (D-pad arr/ab)");
            telemetry.addData("Ruta", "%.0f in adelante, luego %.0f in a la %s",
                    FORWARD_IN, STRAFE_IN, parkSign < 0 ? "derecha" : "izquierda");
            telemetry.addData("Mide con", odometryReady() ? "PINPOINT (odometria)"
                    : "ENCODERS de ruedas (Pinpoint: " + odometry.getStatusName() + ")");
            if (!driveOk()) telemetry.addLine("FALTA un motor del chasis: no se movera");
            showPose();
            telemetry.update();
            sleep(50);
        }
        if (isStopRequested()) return;

        boolean useOdo = odometryReady();
        FieldMap.startHandoff(alliance);               // Pinpoint zero = this alliance's start spot
        if (arm != null) arm.goTo(ArmControl.Position.P1); // resting position during the match
        lights.show(StatusLights.RobotState.AUTONOMOUS); // GO EASY: Vice City Gradient while the auto runs
        ElapsedTime delay = new ElapsedTime();
        while (opModeIsActive() && delay.seconds() < startDelayS) {
            step = String.format("Esperando %.1f s", startDelayS - delay.seconds());
            showRun(useOdo);
        }

        if (driveOk()) {
            if (useOdo) {
                step = "1/2 Adelante (salir)";
                driveToPoint(FORWARD_IN, 0);
                step = "2/2 De lado (estacionar)";
                driveToPoint(FORWARD_IN, parkSign * STRAFE_IN);
            } else {
                step = "1/2 Adelante (salir) - encoders";
                driveByEncoders(FORWARD_IN, 0);
                step = "2/2 De lado (estacionar) - encoders";
                driveByEncoders(0, -parkSign * STRAFE_IN); // strafe RIGHT is positive here
            }
        }
        stopDrive();
        step = "TERMINADO";
        lights.show(StatusLights.RobotState.IDLE); // finished: back to Vice City Afterglow
        while (opModeIsActive()) {
            odometry.update();
            showRun(useOdo);
        }
        stopDrive();
        lights.show(StatusLights.RobotState.IDLE);
    }

    // =====================================================================================
    // Odometry: drive to (x forward, y left) in inches from the start, keeping heading 0
    // =====================================================================================
    private void driveToPoint(double targetX, double targetY) {
        ElapsedTime timeout = new ElapsedTime();
        ElapsedTime settled = new ElapsedTime();
        ElapsedTime loop = new ElapsedTime();
        boolean wasClose = false;
        while (opModeIsActive() && timeout.seconds() < STEP_TIMEOUT_S) {
            double dt = Math.min(loop.seconds(), 0.1);
            loop.reset();
            odometry.update();
            if (odometry.getHealth() == Odometry.Health.FAULT) break; // lost odometry: stop here

            double x = odometry.getX(DistanceUnit.INCH);
            double y = odometry.getY(DistanceUnit.INCH);
            double h = odometry.getHeading(AngleUnit.RADIANS);
            double ex = targetX - x, ey = targetY - y;
            double eh = -Math.toDegrees(AngleUnit.normalizeRadians(h)); // target heading 0
            double dist = Math.hypot(ex, ey);

            boolean close = dist < DONE_DIST_IN && Math.abs(eh) < DONE_HEADING_DEG;
            if (close && !wasClose) settled.reset();
            wasClose = close;
            if (close && settled.seconds() >= SETTLE_S) break;

            // Field error -> robot frame (Pinpoint: +X forward, +Y left, heading CCW +)
            double fwd = ex * Math.cos(h) + ey * Math.sin(h);
            double left = -ex * Math.sin(h) + ey * Math.cos(h);
            double speed = Range.clip(KP_DIST * dist, dist > DONE_DIST_IN ? MIN_POWER : 0, MAX_POWER);
            double scale = dist > 1e-6 ? speed / dist : 0;
            double turnRight = -KP_HEADING * eh; // eh > 0 means turn LEFT (CCW)
            setDrive(fwd * scale, -left * scale, Range.clip(turnRight, -0.3, 0.3), dt);

            step = step.split(" \\|")[0] + String.format(" | faltan %.1f in", dist);
            showRun(true);
        }
        stopDrive();
        sleep(150);
    }

    // =====================================================================================
    // Fallback: wheel encoders (robot-relative inches; strafeRight positive = right)
    // =====================================================================================
    private void driveByEncoders(double forwardIn, double strafeRightIn) {
        int[] start = ticks();
        ElapsedTime timeout = new ElapsedTime();
        ElapsedTime loop = new ElapsedTime();
        while (opModeIsActive() && timeout.seconds() < STEP_TIMEOUT_S) {
            double dt = Math.min(loop.seconds(), 0.1);
            loop.reset();
            int[] now = ticks();
            double dFl = now[0] - start[0], dBl = now[1] - start[1], dFr = now[2] - start[2], dBr = now[3] - start[3];
            double movedFwd = (dFl + dBl + dFr + dBr) / 4.0 / TICKS_PER_IN;
            double movedRight = (dFl - dBl - dFr + dBr) / 4.0 / TICKS_PER_IN / STRAFE_CORRECTION;
            double ef = forwardIn - movedFwd, er = strafeRightIn - movedRight;
            double dist = Math.hypot(ef, er);
            if (dist < DONE_DIST_IN) break;
            double speed = Range.clip(KP_DIST * dist, MIN_POWER, MAX_POWER);
            setDrive(ef / dist * speed, er / dist * speed, 0, dt);
            step = step.split(" \\|")[0] + String.format(" | faltan %.1f in", dist);
            showRun(false);
        }
        stopDrive();
        sleep(150);
    }

    // =====================================================================================
    // Helpers
    // =====================================================================================
    /** Robot-centric mecanum: forward +, strafe right +, turn right +. Ramped like the TeleOp. */
    private void setDrive(double forward, double strafeRight, double turnRight, double dt) {
        double[] target = {
                forward + strafeRight + turnRight,   // FL
                forward - strafeRight + turnRight,   // BL
                forward - strafeRight - turnRight,   // FR
                forward + strafeRight - turnRight    // BR
        };
        double max = 1.0;
        for (double t : target) max = Math.max(max, Math.abs(t));
        double step = ACCEL_PER_S * dt;
        for (int i = 0; i < 4; i++) {
            double t = target[i] / max;
            if (power[i] * t < 0) power[i] = 0;
            power[i] = Math.abs(t) <= Math.abs(power[i]) ? t : power[i] + Range.clip(t - power[i], -step, step);
        }
        fl.setPower(power[0]);
        bl.setPower(power[1]);
        fr.setPower(power[2]);
        br.setPower(power[3]);
    }

    private void stopDrive() {
        for (int i = 0; i < 4; i++) power[i] = 0;
        for (DcMotorEx m : new DcMotorEx[]{fl, bl, fr, br}) if (m != null) m.setPower(0);
    }

    private int[] ticks() {
        return new int[]{fl.getCurrentPosition(), bl.getCurrentPosition(),
                fr.getCurrentPosition(), br.getCurrentPosition()};
    }

    private boolean driveOk() {
        return fl != null && bl != null && fr != null && br != null;
    }

    private boolean odometryReady() {
        return odometry.getHealth() == Odometry.Health.READY;
    }

    private DcMotorEx motor(String name, DcMotorSimple.Direction dir) {
        DcMotorEx m = hardwareMap.tryGet(DcMotorEx.class, name);
        if (m == null) return null;
        m.setDirection(dir);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m.setPower(0);
        return m;
    }

    /** Same INIT rule as every program: servos to their calibrated ZERO (complete pairs only). */
    private void holdServosAtZero() {
        DegreeServo[] arm = RobotServos.armPair(hardwareMap);
        DegreeServo[] turret = RobotServos.turretPair(hardwareMap);
        DegreeServo hood = RobotServos.hood(hardwareMap);
        if (arm[0] != null && arm[1] != null) {
            this.arm = new ArmControl(arm[0], arm[1]);
            this.arm.holdZero();
        }
        if (turret[0] != null && turret[1] != null) { turret[0].holdZero(); turret[1].holdZero(); }
        if (hood != null) hood.holdZero();
    }

    private void showPose() {
        double x = odometry.getX(DistanceUnit.INCH), y = odometry.getY(DistanceUnit.INCH);
        telemetry.addData("Posicion", "X %+.1f in (%+.0f cm) | Y %+.1f in (%+.0f cm) | %+.1f grados",
                x, x * 2.54, y, y * 2.54, odometry.getHeading(AngleUnit.DEGREES));
        telemetry.addData("Pinpoint", odometry.getStatusName());
    }

    private void showRun(boolean useOdo) {
        if (arm != null) arm.update();     // ramp glides to P1 while the auto drives
        FieldMap.touchHandoff();           // the TeleOp's hand-off age counts from the end
        if (arm != null) telemetry.addData("Rampa", arm.describe());
        telemetry.addLine(">> " + step);
        telemetry.addData("Mide con", useOdo ? "Pinpoint" : "encoders de ruedas");
        showPose();
        telemetry.update();
    }
}
