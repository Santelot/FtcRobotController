package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import static org.firstinspires.ftc.teamcode.RobotConfig.*;

/*
 * "Prueba de Odometria" (12 Dec 2026) - why is the position wrong? Three 1-minute tests.
 *
 *   A (robot STILL) ... zero here: X = 0, Y = 0, heading = 0 (also recalibrates the IMU).
 *   Sticks ............ drive, ROBOT-oriented, slow (40%). L3 = 100%.
 *
 *   1. SPIN: A, then spin in place 5 turns (right stick), stop.  X and Y must stay within ~1 in.
 *      If they drift a lot (often in a circle), the pod OFFSETS in Odometry.java are wrong.
 *   2. STRAIGHT: A, drive exactly 4 tiles forward (94.2 in): X ~ 94, Y ~ 0.
 *      Then A, 4 tiles to the LEFT: Y ~ 94, X ~ 0.  Way off = pod slipping / wrong pod setting;
 *      wrong SIGN = pod direction.
 *   3. PODS: robot lifted, roll each pod wheel by hand: its raw count must change smoothly.
 *      A count that freezes or jumps = loose cable or worn pod.
 *   Also watch the fault counters: "pods" above 0 = a pod lost contact (real position loss).
 *   Robot still: the heading must not creep. If it does, re-zero (A) with the robot STILL.
 */
@TeleOp(name = "Prueba de Odometria", group = "Diagnostico")
public class OdometryTest extends LinearOpMode {

    public static final double SLOW = 0.40;

    @Override
    public void runOpMode() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        DcMotorEx fl = motor(FRONT_LEFT, FRONT_LEFT_DIR), bl = motor(BACK_LEFT, BACK_LEFT_DIR);
        DcMotorEx fr = motor(FRONT_RIGHT, FRONT_RIGHT_DIR), br = motor(BACK_RIGHT, BACK_RIGHT_DIR);
        boolean driveOk = fl != null && bl != null && fr != null && br != null;
        Odometry odo = new Odometry(hardwareMap, true, true);   // forced on (even with USE_ODOMETRY off)

        double turned = 0, lastH = 0, maxDrift = 0;
        boolean lastA = false;
        ElapsedTime aTimer = new ElapsedTime();

        while (opModeInInit()) {
            odo.update();
            telemetry.addLine("PRUEBA DE ODOMETRIA - robot QUIETO mientras calibra.");
            telemetry.addData("Pinpoint", odo.getStatusName());
            telemetry.addLine("A = cero aqui | sticks = manejar lento | ver las 3 pruebas al dar PLAY");
            telemetry.update();
            sleep(50);
        }

        while (opModeIsActive()) {
            odo.update();
            boolean a = gamepad1.a;
            if (a && !lastA) {
                odo.resetAndCalibrate();
                turned = 0;
                lastH = 0;
                maxDrift = 0;
                aTimer.reset();
            }
            lastA = a;

            double h = odo.getHeading(AngleUnit.DEGREES);
            turned += FieldMap.wrapDeg(h - lastH);
            lastH = h;
            double x = odo.getX(DistanceUnit.INCH), y = odo.getY(DistanceUnit.INCH);
            maxDrift = Math.max(maxDrift, Math.hypot(x, y));

            if (driveOk) {
                double k = gamepad1.left_stick_button ? 1.0 : SLOW;
                double f = -gamepad1.left_stick_y * k, s = gamepad1.left_stick_x * k, t = gamepad1.right_stick_x * k;
                double m = Math.max(1, Math.abs(f) + Math.abs(s) + Math.abs(t));
                fl.setPower((f + s + t) / m);
                bl.setPower((f - s + t) / m);
                fr.setPower((f - s - t) / m);
                br.setPower((f + s - t) / m);
            }

            telemetry.addData("Posicion", "X %+.1f in (adelante) | Y %+.1f in (izquierda) | heading %+.1f grados", x, y, h);
            telemetry.addData("Giro total", "%.2f vueltas | lo mas lejos del cero: %.1f in", turned / 360.0, maxDrift);
            telemetry.addData("Pods (cuentas crudas)", "X %d | Y %d", odo.getEncoderX(), odo.getEncoderY());
            telemetry.addData("Pinpoint", odo.getStatusName());
            if (aTimer.seconds() < 1.0) telemetry.addLine(">> CERO: robot QUIETO 1 s");
            telemetry.addLine("");
            telemetry.addLine("1 GIRO: A, girar 5 vueltas en su lugar, parar -> X y Y < 1 in. Si se van: offsets de pods mal.");
            telemetry.addLine("2 RECTO: A, 4 tiles adelante -> X ~94, Y ~0. A, 4 tiles a la izquierda -> Y ~94.");
            telemetry.addLine("3 PODS: robot levantado, girar cada rueda a mano -> su cuenta cambia suave.");
            telemetry.addLine("'pods' > 0 en las fallas = un pod perdio contacto (cable o resorte).");
            if (!driveOk) telemetry.addLine("Falta un motor del chasis: empuja el robot a mano.");
            telemetry.update();
        }
        if (driveOk) for (DcMotorEx mm : new DcMotorEx[]{fl, bl, fr, br}) mm.setPower(0);
    }

    private DcMotorEx motor(String name, DcMotorSimple.Direction dir) {
        DcMotorEx m = hardwareMap.tryGet(DcMotorEx.class, name);
        if (m == null) return null;
        m.setDirection(dir);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m.setPower(0);
        return m;
    }
}
