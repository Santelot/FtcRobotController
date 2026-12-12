package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.io.FileWriter;
import java.util.ArrayList;
import java.util.List;

import static org.firstinspires.ftc.teamcode.RobotConfig.*;

/*
 * "Diagnostico de Shooter" (12 Dec 2026) - why does the flywheel stop reaching its speed in matches?
 * ROBOT ON BLOCKS (wheels off the ground) for test 5. No pollen loaded. Press A to start; ~2.5 min.
 *
 *  1 REST ......... battery volts with nothing running.
 *  2 SPIN-UP x3 ... time 0 -> 1300 ready, final speed, power, volts.
 *  3 HOLD 6 s ..... speed wobble and the power needed (power creeping up = drag / heat).
 *  4 COAST-DOWN ... power cut at 1300: seconds to fall to 600 (short = mechanical drag).
 *  5 DRIVE LOAD ... hold 1300 while all 4 drive motors run full (match current): min volts, min speed.
 *  6 MATCH x12 .... 4 s on / 3 s off: spin-up time per cycle (growing = heat or battery).
 *  Throughout: ENCODER dropouts (power on, speed 0) and jumps, slowest loop.
 * Results stay on screen and go to /sdcard/FIRST/shooter_diag.csv (Android Studio > Device Explorer).
 */
@TeleOp(name = "Diagnostico de Shooter", group = "Diagnostico")
public class ShooterDiag extends LinearOpMode {

    public static final double TEST_TPS = 1300;
    private DcMotorEx shooter;
    private DcMotorEx[] drive;
    private ShooterController ctl;
    private final List<String> results = new ArrayList<>();
    private final StringBuilder csv = new StringBuilder("t,test,target,vel,power,volts,ready,loop_ms\n");
    private final ElapsedTime clock = new ElapsedTime(), loop = new ElapsedTime();
    private double lastVel = 0, maxLoopMs = 0;
    private int dropouts = 0, jumps = 0;
    private String test = "";

    @Override
    public void runOpMode() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        shooter = hardwareMap.tryGet(DcMotorEx.class, SHOOTER);
        if (shooter != null) {
            shooter.setDirection(SHOOTER_DIR);
            shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            ctl = new ShooterController(shooter, hardwareMap);
        }
        drive = new DcMotorEx[]{motor(FRONT_LEFT, FRONT_LEFT_DIR), motor(BACK_LEFT, BACK_LEFT_DIR),
                motor(FRONT_RIGHT, FRONT_RIGHT_DIR), motor(BACK_RIGHT, BACK_RIGHT_DIR)};
        while (opModeInInit()) {
            telemetry.addLine("DIAGNOSTICO DE SHOOTER - ~2.5 min");
            telemetry.addLine("ROBOT SOBRE BLOQUES (ruedas en el aire). SIN pollen. Bateria la de partido.");
            telemetry.addLine(shooter == null ? "FALTA el motor shooter en la configuracion" : "PLAY y luego A para empezar");
            telemetry.update();
            sleep(50);
        }
        if (shooter == null) return;
        while (opModeIsActive() && !gamepad1.a) { telemetry.addLine("A = empezar (robot sobre bloques)"); telemetry.update(); }
        clock.reset();
        loop.reset();

        // 1 REST
        test = "1 reposo";
        double v0 = avgVolts(2.0);
        results.add(String.format("1 Bateria en reposo: %.2f V %s", v0, v0 < 12.5 ? "<< BAJA, cambiala" : "ok"));

        // 2 SPIN-UP x3
        for (int i = 1; i <= 3 && opModeIsActive(); i++) {
            test = "2 arranque " + i;
            double ts = spinUp(TEST_TPS, 5.0);
            results.add(String.format("2.%d Arranque a %.0f: %s | vel %.0f | pot %.2f | %.2f V", i, TEST_TPS,
                    ts < 0 ? "NO LLEGO en 5 s" : String.format("%.2f s", ts), ctl.getVelocity(), ctl.getPower(), ctl.getVolts()));
            stopFor(2.0);
        }

        // 3 HOLD
        test = "3 sostener";
        spinUp(TEST_TPS, 5.0);
        double[] h = hold(TEST_TPS, 6.0, false);
        results.add(String.format("3 Sostener 6 s: vel %.0f-%.0f (prom %.0f) | pot prom %.2f max %.2f | min %.2f V",
                h[0], h[1], h[2], h[3], h[4], h[5]));

        // 4 COAST-DOWN
        test = "4 inercia";
        spinUp(TEST_TPS, 5.0);
        hold(TEST_TPS, 1.0, false);
        ElapsedTime c = new ElapsedTime();
        shooter.setPower(0);
        ctl.update(0, 0);
        while (opModeIsActive() && Math.abs(shooter.getVelocity()) > 600 && c.seconds() < 15) sample(0);
        results.add(String.format("4 Inercia 1300 -> 600: %.1f s %s", c.seconds(), c.seconds() < 2.0 ? "<< MUCHA FRICCION" : ""));
        stopFor(2.0);

        // 5 DRIVE LOAD
        test = "5 carga chasis";
        spinUp(TEST_TPS, 5.0);
        double[] d = hold(TEST_TPS, 4.0, true);
        results.add(String.format("5 Con chasis a tope: vel min %.0f (prom %.0f) | pot max %.2f | min %.2f V %s",
                d[0], d[2], d[4], d[5], d[0] < TEST_TPS - 100 ? "<< SE CAE CON EL CHASIS" : ""));
        stopFor(2.0);

        // 6 MATCH x12
        StringBuilder cyc = new StringBuilder();
        double first = -1, worst = 0;
        for (int i = 1; i <= 12 && opModeIsActive(); i++) {
            test = "6 ciclo " + i;
            double ts = spinUp(TEST_TPS, 4.0);
            hold(TEST_TPS, Math.max(0, 4.0 - Math.max(ts, 0)), false);
            if (first < 0) first = ts;
            worst = Math.max(worst, ts < 0 ? 9 : ts);
            cyc.append(ts < 0 ? " X" : String.format(" %.1f", ts));
            stopFor(3.0);
        }
        results.add("6 Ciclos (s hasta velocidad):" + cyc + (worst > first + 0.5 ? "  << CADA VEZ MAS LENTO" : ""));
        results.add(String.format("Encoder: %d caidas a 0 con potencia, %d saltos | ciclo mas lento %.0f ms %s",
                dropouts, jumps, maxLoopMs, dropouts + jumps > 0 ? "<< REVISA CABLE DEL ENCODER" : "ok"));
        shooter.setPower(0);
        save();
        while (opModeIsActive()) {
            telemetry.addLine("RESULTADOS (tambien en /sdcard/FIRST/shooter_diag.csv):");
            for (String r : results) telemetry.addLine(r);
            telemetry.update();
            sleep(100);
        }
    }

    /** Spin up to tps; seconds until ShooterController says ready, or -1. */
    private double spinUp(double tps, double maxS) {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < maxS) {
            sample(tps);
            if (ctl.ready()) return t.seconds();
        }
        return -1;
    }

    /** Hold tps for s seconds; returns {minVel, maxVel, avgVel, avgPow, maxPow, minVolts}. */
    private double[] hold(double tps, double s, boolean driveLoad) {
        double mn = 1e9, mx = 0, sv = 0, sp = 0, mp = 0, mv = 99;
        int n = 0;
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < s) {
            if (driveLoad) for (int i = 0; i < 4; i++) if (drive[i] != null) drive[i].setPower(i < 2 ? 1 : -1); // spin in place
            sample(tps);
            double v = ctl.getVelocity();
            mn = Math.min(mn, v); mx = Math.max(mx, v); sv += v; sp += ctl.getPower(); mp = Math.max(mp, ctl.getPower());
            mv = Math.min(mv, ctl.getVolts());
            n++;
        }
        for (DcMotorEx m : drive) if (m != null) m.setPower(0);
        return new double[]{mn, mx, sv / Math.max(1, n), sp / Math.max(1, n), mp, mv};
    }

    private void stopFor(double s) {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < s) sample(0);
    }

    private double avgVolts(double s) {
        ElapsedTime t = new ElapsedTime();
        double sum = 0;
        int n = 0;
        while (opModeIsActive() && t.seconds() < s) { sample(0); sum += ctl.getVolts(); n++; }
        return sum / Math.max(1, n);
    }

    /** One control loop + checks + log line. */
    private void sample(double tps) {
        double dt = loop.seconds();
        loop.reset();
        maxLoopMs = Math.max(maxLoopMs, dt * 1000);
        ctl.update(tps, Math.min(dt, 0.1));
        double raw = Math.abs(shooter.getVelocity());
        if (tps > 0 && ctl.getPower() > 0.3 && raw < 20 && clock.seconds() > 1) dropouts++;
        if (Math.abs(raw - lastVel) > 500) jumps++;
        lastVel = raw;
        if (csv.length() < 2_000_000)
            csv.append(String.format("%.3f,%s,%.0f,%.0f,%.3f,%.2f,%d,%.1f\n", clock.seconds(), test, tps, raw,
                    ctl.getPower(), ctl.getVolts(), ctl.ready() ? 1 : 0, dt * 1000));
        telemetry.addLine("PRUEBA " + test);
        telemetry.addLine(ctl.describe());
        for (String r : results) telemetry.addLine(r);
        telemetry.update();
    }

    private void save() {
        try (FileWriter w = new FileWriter("/sdcard/FIRST/shooter_diag.csv")) {
            w.write(csv.toString());
        } catch (Exception e) {
            results.add("No se pudo guardar el CSV: " + e.getMessage());
        }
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
