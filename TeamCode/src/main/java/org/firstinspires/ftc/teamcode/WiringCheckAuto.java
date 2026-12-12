package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.ArrayList;
import java.util.List;

import static org.firstinspires.ftc.teamcode.RobotConfig.*;

/*
 * "Revision de Cableado" - gentle wiring check for the new robot.
 *
 * Runs once, in this order:
 *   1. Chassis drives forward a little (~20 cm) and checks every wheel encoder.
 *   2. Arm lowers a little and comes back up (servos 0 and 5, moved together).
 *   3. Turret turns a little each way and back (servos 1 and 4, always the SAME direction:
 *      they drive one shared gear).
 *   4. Shooter spins up softly, its encoder is checked, then it coasts down.
 *   5. Intake + indexer spin softly together, opposite directions (TEST_INTAKE_INDEXER).
 *   6. Hood rises a little and comes back (TEST_HOOD).
 *   7. Sensors: Prism (always), Pinpoint and HuskyLens (only when switched on in RobotConfig).
 *   A summary then stays on the Driver Hub: OK / FALLA / REVISAR / OMITIDO for each device.
 *
 * SAFETY BUILT IN
 *   - Low power and soft ramps on every motor. The shooter coasts down (FLOAT), never brakes.
 *   - Servos are driven in DEGREES (DegreeServo). They move SLOWLY (TEST_SERVO_SPEED_DEG_S) and
 *     only a few degrees (the *_TEST_DEG values), and never past their limits in RobotConfig.
 *   - A servo pair (arm, turret) or the intake/indexer pair is NEVER moved if one of the two is
 *     missing from the configuration: moving only one side would fight the other.
 *   - The drive stops at once if any wheel spins backwards (a reversed motor fighting the rest).
 *   - The intake/indexer stop at once if neither turns (wrong direction = they fight each other).
 *   - STOP on the Driver Hub ends everything at any moment.
 *
 * BEFORE THE FIRST RUN
 *   - Robot on the floor with ~50 cm clear in front.
 *   - Calibrate the servo ZEROs (RobotConfig) with "Calibracion de Servos". A servo is unpowered
 *     until its first command, and that first command jumps STRAIGHT to ZERO at full speed.
 *     If ZERO does not match the start pose, the piece jumps.
 *
 * DRIVER HUB CONFIGURATION: names, ports, directions and servo ZEROs live in RobotConfig.java
 *   A device missing from the configuration does not crash the program: it shows as FALLA
 *   and its step is skipped.
 */
@Autonomous(name = "Revision de Cableado", group = "Diagnostico")
public class WiringCheckAuto extends LinearOpMode {

    // Names, directions, servo ZEROs and USE_ODOMETRY / USE_HUSKYLENS live in RobotConfig.java.

    // ---------------- Chassis ----------------

    public static final double DRIVE_POWER = 0.25;       // max power while driving (0-1)
    public static final int DRIVE_TARGET_TICKS = 300;    // ~0.56 rev on a 312 rpm motor (~18 cm, 104 mm wheel)
    public static final double DRIVE_TIMEOUT_S = 1.5;    // hard limit, even if encoders say nothing
    public static final double DRIVE_RAMP_S = 0.4;      // time to reach DRIVE_POWER
    public static final int MIN_TICKS_OK = 40;           // less than this = "didn't move"

    // ---------------- Servos (degrees from the start pose) ----------------
    // STRENGTH for this test: every servo moves at this speed (limits/directions: RobotConfig).
    public static final double TEST_SERVO_SPEED_DEG_S = 27;
    public static final double SERVO_PAUSE_S = 0.5;      // pause between moves

    // POSITION for this test
    public static final double ARM_TEST_DEG = 10;        // arm goes DOWN this much and back
    public static final double TURRET_TEST_DEG = 20;     // turret turns this much each way (was ~11)
    public static final boolean TEST_HOOD = true;
    public static final double HOOD_TEST_DEG = 8;        // hood goes UP (counterclockwise) this much

    // ---------------- Shooter ----------------
    public static final double SHOOTER_POWER = 0.30;
    public static final double SHOOTER_RAMP_S = 1.0;     // ramp up and ramp down time
    public static final double SHOOTER_HOLD_S = 1.5;
    public static final double MIN_VELOCITY_OK = 100;    // ticks/s; less = "didn't spin"

    // ---------------- Intake + indexer ----------------
    // Mechanically bound: opposite directions (RobotConfig) and always the exact same power.
    public static final boolean TEST_INTAKE_INDEXER = true;
    public static final double INTAKE_POWER = 0.25;
    public static final double INTAKE_RAMP_S = 0.5;
    public static final double INTAKE_HOLD_S = 1.0;

    // ---------------- Odometry / HuskyLens (NEXT UPGRADES - ready, switched off) ----------------
    // Switch on with USE_ODOMETRY in RobotConfig. The drive step then also checks that the
    // Pinpoint saw the robot move forward.
    public static final double MIN_ODO_MM_OK = 20;

    // ---------------- Internals ----------------
    private static final String OK = "OK";
    private static final String FAIL = "FALLA";
    private static final String CHECK = "REVISAR";
    private static final String SKIP = "OMITIDO";

    private DcMotorEx frontLeft, backLeft, frontRight, backRight, shooter, intake, indexer;
    private DegreeServo arm1, arm2, turret1, turret2, hood;
    private StatusLights lights;
    private Odometry odometry; // stays null while USE_ODOMETRY is false
    private TagVision vision;  // stays null while USE_HUSKYLENS is false
    private String prismStatus = "";

    private final List<String> results = new ArrayList<>();
    private boolean anyFailure = false;
    private String currentStep = "";

    @Override
    public void runOpMode() {
        // Read all hub sensors in one go each loop (faster encoder reads).
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        frontLeft = motor(FRONT_LEFT, FRONT_LEFT_DIR, DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft = motor(BACK_LEFT, BACK_LEFT_DIR, DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight = motor(FRONT_RIGHT, FRONT_RIGHT_DIR, DcMotor.ZeroPowerBehavior.BRAKE);
        backRight = motor(BACK_RIGHT, BACK_RIGHT_DIR, DcMotor.ZeroPowerBehavior.BRAKE);
        shooter = motor(SHOOTER, SHOOTER_DIR, DcMotor.ZeroPowerBehavior.FLOAT);
        intake = motor(INTAKE, INTAKE_DIR, DcMotor.ZeroPowerBehavior.FLOAT);
        indexer = motor(INDEXER, INDEXER_DIR, DcMotor.ZeroPowerBehavior.FLOAT);

        // Servos are only looked up here. They stay unpowered until their test step.
        DegreeServo[] arm = RobotServos.armPair(hardwareMap);
        DegreeServo[] turret = RobotServos.turretPair(hardwareMap);
        arm1 = arm[0];
        arm2 = arm[1];
        turret1 = turret[0];
        turret2 = turret[1];
        hood = RobotServos.hood(hardwareMap);
        for (DegreeServo s : new DegreeServo[]{arm1, arm2, turret1, turret2, hood}) {
            if (s != null) s.setSpeed(TEST_SERVO_SPEED_DEG_S);
        }
        // INIT: every servo to its ZERO (calibrated start pose). A pair only if both are there.
        if (arm1 != null && arm2 != null) { arm1.holdZero(); arm2.holdZero(); }
        if (turret1 != null && turret2 != null) { turret1.holdZero(); turret2.holdZero(); }
        if (hood != null) hood.holdZero();

        lights = new StatusLights(hardwareMap);
        lights.show(StatusLights.RobotState.IDLE); // Afterglow while waiting: LEDs on = Prism OK
        prismStatus = lights.diagnostics();

        if (USE_HUSKYLENS) {
            vision = new TagVision(hardwareMap);
        }

        if (USE_ODOMETRY) {
            odometry = new Odometry(hardwareMap); // zeroes + calibrates: robot must be still
            lights.show(StatusLights.RobotState.CALIBRATING);
        }

        while (opModeInInit()) {
            if (odometry != null) {
                odometry.update();
                if (odometry.getHealth() == Odometry.Health.READY) {
                    lights.show(StatusLights.RobotState.IDLE);
                }
            }
            showInitReport();
            sleep(50);
        }
        if (isStopRequested()) return;

        lights.show(StatusLights.RobotState.SPINNING_UP); // slow orange pulse = test running

        stepDrive();
        stepArm();
        stepTurret();
        stepShooter();

        if (TEST_INTAKE_INDEXER) stepIntakeIndexer();
        else record("Intake + indexer", SKIP, "TEST_INTAKE_INDEXER = false");

        if (TEST_HOOD) stepHood();
        else record("Hood (servo)", SKIP, "TEST_HOOD = false");

        stepSensors();

        stopMotors();
        lights.show(anyFailure ? StatusLights.RobotState.FAULT : StatusLights.RobotState.READY_TO_SHOOT);
        currentStep = anyFailure ? "TERMINADO CON FALLAS (LED rojo)" : "TERMINADO (LED cian)";

        while (opModeIsActive()) {
            showProgress();
            sleep(100);
        }
        stopMotors();
        // The Prism keeps showing its last animation after a program ends; don't leave the
        // red "something failed" blink on for the next program.
        lights.show(StatusLights.RobotState.IDLE);
    }

    // =====================================================================================
    // Step 1: chassis
    // =====================================================================================
    private void stepDrive() {
        DcMotorEx[] wheels = {frontLeft, backLeft, frontRight, backRight};
        String[] labels = {"Rueda FL (EH 2)", "Rueda BL (EH 3)", "Rueda FR (EH 1)", "Rueda BR (EH 0)"};

        boolean missing = false;
        for (int i = 0; i < 4; i++) {
            if (wheels[i] == null) {
                record(labels[i], FAIL, "no esta en la configuracion");
                missing = true;
            }
        }
        if (missing) {
            record("Avanzar", SKIP, "falta un motor del chasis: no se mueve el robot");
            return;
        }

        currentStep = "1/6 Chasis: avanzando un poco";
        int[] start = new int[4];
        for (int i = 0; i < 4; i++) start[i] = wheels[i].getCurrentPosition();
        double odoStartMm = readOdometryXmm();

        String abortReason = null;
        ElapsedTime t = new ElapsedTime();
        driveLoop:
        while (opModeIsActive()) {
            double s = t.seconds();
            int[] d = deltas(wheels, start);
            double avg = (d[0] + d[1] + d[2] + d[3]) / 4.0;

            if (avg >= DRIVE_TARGET_TICKS) break;
            if (s > DRIVE_TIMEOUT_S) break;
            if (s > 0.3) {
                for (int i = 0; i < 4; i++) {
                    if (d[i] < -MIN_TICKS_OK) {
                        abortReason = labels[i] + " gira hacia atras, se detuvo para no forzar";
                        break driveLoop;
                    }
                }
            }

            double rampUp = Math.min(1.0, s / DRIVE_RAMP_S);
            double rampDown = Range.clip((DRIVE_TARGET_TICKS - avg) / (0.3 * DRIVE_TARGET_TICKS), 0.4, 1.0);
            setPower(wheels, DRIVE_POWER * rampUp * rampDown);

            telemetry.addData("Ticks FL/BL/FR/BR", "%d / %d / %d / %d", d[0], d[1], d[2], d[3]);
            showProgress();
        }
        setPower(wheels, 0);
        pause(0.4); // let the robot settle before reading

        int[] d = deltas(wheels, start);
        for (int i = 0; i < 4; i++) {
            if (d[i] >= MIN_TICKS_OK) {
                record(labels[i], OK, String.format("+%d ticks", d[i]));
            } else if (d[i] <= -MIN_TICKS_OK) {
                record(labels[i], FAIL, String.format("%d ticks: gira al reves, cambia su _DIR", d[i]));
            } else {
                record(labels[i], FAIL, String.format("%d ticks: motor o cable de encoder sin senal", d[i]));
            }
        }
        if (abortReason != null) record("Avanzar", FAIL, abortReason);

        checkOdometryAfterDrive(odoStartMm);
    }

    // =====================================================================================
    // Step 2: arm (servos 0 and 5)
    // =====================================================================================
    private void stepArm() {
        String label = "Brazo (servos 0 y 5)";
        if (arm1 == null || arm2 == null) {
            record(label, FAIL, DeviceCheck.whyNoServo(hardwareMap, arm1 == null ? ARM_SERVO_1 : ARM_SERVO_2)
                    + " (no se movio ninguno)");
            return;
        }
        currentStep = "2/6 Brazo: bajar " + (int) ARM_TEST_DEG + " grados y subir";

        arm1.holdZero(); // first command: servos turn on and hold the start pose
        arm2.holdZero();
        pause(SERVO_PAUSE_S);
        moveServos(arm1, ARM_TEST_DEG, arm2, ARM_TEST_DEG);
        pause(SERVO_PAUSE_S);
        moveServos(arm1, 0, arm2, 0);
        pause(SERVO_PAUSE_S);

        record(label, CHECK, "bajo y subio " + (int) ARM_TEST_DEG + " grados parejo? Un lado mas: ARM_*_SCALE."
                + " Se torcio o zumbo: ARM_SERVOS_MIRRORED");
    }

    // =====================================================================================
    // Step 3: turret (servos 1 and 4, always the SAME direction - one shared gear)
    // =====================================================================================
    private void stepTurret() {
        String label = "Torreta (servos 1 y 4)";
        if (turret1 == null || turret2 == null) {
            record(label, FAIL, DeviceCheck.whyNoServo(hardwareMap, turret1 == null ? TURRET_SERVO_1 : TURRET_SERVO_2)
                    + " (no se movio ninguno)");
            return;
        }
        currentStep = "3/6 Torreta: girar " + (int) TURRET_TEST_DEG + " grados a cada lado";

        turret1.holdZero();
        turret2.holdZero();
        pause(SERVO_PAUSE_S);
        moveServos(turret1, TURRET_TEST_DEG, turret2, TURRET_TEST_DEG);   // left
        pause(SERVO_PAUSE_S);
        moveServos(turret1, -TURRET_TEST_DEG, turret2, -TURRET_TEST_DEG); // right
        pause(SERVO_PAUSE_S);
        moveServos(turret1, 0, turret2, 0);                               // center
        pause(SERVO_PAUSE_S);

        record(label, CHECK, "giro " + (int) TURRET_TEST_DEG + " grados a la IZQUIERDA primero, luego a la"
                + " derecha y regreso al centro sin zumbar?");
    }

    // =====================================================================================
    // Step 4: shooter (Control Hub motor 0)
    // =====================================================================================
    private void stepShooter() {
        String label = "Shooter (CH 0)";
        if (shooter == null) {
            record(label, FAIL, "no esta en la configuracion");
            return;
        }
        currentStep = "4/6 Shooter: acelerando suave";

        double peak = 0; // velocity with the largest magnitude, keeps its sign
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < SHOOTER_RAMP_S) {
            shooter.setPower(SHOOTER_POWER * t.seconds() / SHOOTER_RAMP_S);
            showProgress();
        }
        t.reset();
        while (opModeIsActive() && t.seconds() < SHOOTER_HOLD_S) {
            shooter.setPower(SHOOTER_POWER);
            double v = shooter.getVelocity();
            if (Math.abs(v) > Math.abs(peak)) peak = v;
            telemetry.addData("Velocidad shooter", "%.0f ticks/s", v);
            showProgress();
        }
        currentStep = "4/6 Shooter: frenando suave";
        t.reset();
        while (opModeIsActive() && t.seconds() < SHOOTER_RAMP_S) {
            shooter.setPower(SHOOTER_POWER * (1.0 - t.seconds() / SHOOTER_RAMP_S));
            showProgress();
        }
        shooter.setPower(0); // FLOAT: the flywheel coasts to a stop

        if (peak >= MIN_VELOCITY_OK) {
            record(label, OK, String.format("%.0f ticks/s", peak));
        } else if (peak <= -MIN_VELOCITY_OK) {
            record(label, FAIL, String.format("%.0f ticks/s: gira al reves, cambia SHOOTER_DIR", peak));
        } else {
            record(label, FAIL, "encoder sin senal. Si la rueda SI giro, es el cable del encoder");
        }
    }

    // =====================================================================================
    // Optional: intake + indexer (mechanically bound, opposite, same power)
    // =====================================================================================
    private void stepIntakeIndexer() {
        String label = "Intake + indexer";
        if (intake == null || indexer == null) {
            record(label, FAIL, "falta " + (intake == null ? INTAKE : INDEXER)
                    + " en la configuracion: no se movio ninguno");
            return;
        }
        currentStep = "5/6 Intake + indexer: giro suave";

        double peakIntake = 0, peakIndexer = 0;
        String abortReason = null;
        double total = 2 * INTAKE_RAMP_S + INTAKE_HOLD_S;
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < total) {
            double s = t.seconds();
            double f;
            if (s < INTAKE_RAMP_S) f = s / INTAKE_RAMP_S;
            else if (s < INTAKE_RAMP_S + INTAKE_HOLD_S) f = 1.0;
            else f = (total - s) / INTAKE_RAMP_S;
            double power = INTAKE_POWER * f;
            intake.setPower(power);   // same command to both, back to back
            indexer.setPower(power);

            double vIn = intake.getVelocity(), vIdx = indexer.getVelocity();
            if (Math.abs(vIn) > Math.abs(peakIntake)) peakIntake = vIn;
            if (Math.abs(vIdx) > Math.abs(peakIndexer)) peakIndexer = vIdx;

            // Full power for a moment and neither turns -> they are fighting each other.
            if (s > INTAKE_RAMP_S + 0.3 && Math.abs(peakIntake) < MIN_VELOCITY_OK
                    && Math.abs(peakIndexer) < MIN_VELOCITY_OK) {
                abortReason = "ninguno giro: se estan peleando, revisa INDEXER_DIR";
                break;
            }
            telemetry.addData("Vel intake / indexer", "%.0f / %.0f ticks/s", vIn, vIdx);
            showProgress();
        }
        intake.setPower(0);
        indexer.setPower(0);

        if (abortReason != null) {
            record(label, FAIL, abortReason);
        } else if (peakIntake >= MIN_VELOCITY_OK && peakIndexer >= MIN_VELOCITY_OK) {
            record(label, OK, String.format("%.0f / %.0f ticks/s", peakIntake, peakIndexer));
        } else {
            record(label, FAIL, String.format("%.0f / %.0f ticks/s: revisa direcciones y cables",
                    peakIntake, peakIndexer));
        }
    }

    // =====================================================================================
    // Optional: hood servo
    // =====================================================================================
    private void stepHood() {
        String label = "Hood (servo)";
        if (hood == null) {
            record(label, FAIL, DeviceCheck.whyNoServo(hardwareMap, HOOD_SERVO));
            return;
        }
        currentStep = "6/6 Hood: subir " + (int) HOOD_TEST_DEG + " grados (alejandose del chasis) y regresar";
        hood.holdZero();
        pause(SERVO_PAUSE_S);
        moveServos(hood, HOOD_TEST_DEG, null, 0);
        pause(SERVO_PAUSE_S);
        moveServos(hood, 0, null, 0);
        record(label, CHECK, "subio " + (int) HOOD_TEST_DEG + " grados ALEJANDOSE del chasis y regreso?"
                + " Si fue hacia el chasis: PARA y avisa (HOOD_DIRECTION)");
    }

    // =====================================================================================
    // Sensors
    // =====================================================================================
    private void stepSensors() {
        String prismInfo = lights.diagnostics();
        if (!lights.isResponding()) {
            record("Prism LEDs (I2C)", FAIL, prismInfo);
        } else if (lights.getNumberOfLEDs() == 0) {
            record("Prism LEDs (I2C)", FAIL, prismInfo + ": el Prism cree que no tiene LEDs (largo de tira = 0)");
        } else {
            record("Prism LEDs (I2C)", CHECK, prismInfo + ". Pulso naranja durante la prueba?");
        }
        if (odometry == null) {
            record("Pinpoint", SKIP, "siguiente mejora: USE_ODOMETRY = false");
        }
        if (vision == null) {
            record("HuskyLens", SKIP, "siguiente mejora: USE_HUSKYLENS = false");
        } else if (!vision.isConnected()) {
            record("HuskyLens", FAIL, "no responde: revisa 'huskylens' en la configuracion y el cable I2C");
        } else {
            vision.update();
            record("HuskyLens", OK, "responde (" + vision.getTagsSeen() + " tags a la vista)");
        }
    }

    // ---------------- Odometry hooks (only active when USE_ODOMETRY = true) ----------------
    private double readOdometryXmm() {
        if (odometry == null) return 0;
        odometry.update();
        return odometry.getX(DistanceUnit.MM);
    }

    private void checkOdometryAfterDrive(double startXmm) {
        if (odometry == null) return;
        if (!odometry.isConnected()) {
            record("Pinpoint", FAIL, "no esta 'pinpoint' en la configuracion");
            return;
        }
        double dx = readOdometryXmm() - startXmm;
        String health = odometry.getStatusName();
        if (odometry.getHealth() == Odometry.Health.FAULT) {
            record("Pinpoint", FAIL, health);
        } else if (dx >= MIN_ODO_MM_OK) {
            record("Pinpoint (pod X)", OK, String.format("+%.0f mm", dx));
        } else if (dx <= -MIN_ODO_MM_OK) {
            record("Pinpoint (pod X)", FAIL, String.format("%.0f mm: cambia X_POD_DIRECTION", dx));
        } else {
            record("Pinpoint (pod X)", FAIL, String.format("%.0f mm: pod sin senal (%s)", dx, health));
        }
    }

    // =====================================================================================
    // Helpers
    // =====================================================================================
    private DcMotorEx motor(String name, DcMotorSimple.Direction dir, DcMotor.ZeroPowerBehavior zpb) {
        DcMotorEx m = hardwareMap.tryGet(DcMotorEx.class, name);
        if (m == null) return null;
        m.setDirection(dir);
        m.setZeroPowerBehavior(zpb);
        m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // plain power; encoder is still read
        m.setPower(0);
        return m;
    }

    /**
     * Moves one or two servos to their targets (degrees) at their set speed and waits until both
     * arrive. b may be null.
     */
    private void moveServos(DegreeServo a, double aDeg, DegreeServo b, double bDeg) {
        a.setTarget(aDeg);
        if (b != null) b.setTarget(bDeg);
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive()) {
            double dt = t.seconds();
            t.reset();
            a.update(dt);
            if (b != null) b.update(dt);
            showProgress();
            if (a.atTarget() && (b == null || b.atTarget())) break;
            sleep(10);
        }
    }

    private int[] deltas(DcMotorEx[] motors, int[] start) {
        int[] d = new int[motors.length];
        for (int i = 0; i < motors.length; i++) d[i] = motors[i].getCurrentPosition() - start[i];
        return d;
    }

    private void setPower(DcMotorEx[] motors, double power) {
        for (DcMotorEx m : motors) m.setPower(power);
    }

    private void stopMotors() {
        DcMotorEx[] all = {frontLeft, backLeft, frontRight, backRight, shooter, intake, indexer};
        for (DcMotorEx m : all) if (m != null) m.setPower(0);
    }

    private void pause(double seconds) {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < seconds) {
            showProgress();
            sleep(20);
        }
    }

    private void record(String device, String status, String detail) {
        if (FAIL.equals(status)) anyFailure = true;
        results.add(String.format("[%s] %s: %s", status, device, detail));
    }

    private void showProgress() {
        telemetry.addLine(">> " + currentStep);
        for (String r : results) telemetry.addLine(r);
        telemetry.update();
    }

    private void showInitReport() {
        telemetry.addLine("REVISION DE CABLEADO - robot en el piso, ~50 cm libres al frente");
        telemetry.addLine("Servos ya en su CERO (rampa arriba, torreta al centro, hood abajo)");
        telemetry.addLine("");
        telemetry.addData(FRONT_LEFT, found(frontLeft));
        telemetry.addData(BACK_LEFT, found(backLeft));
        telemetry.addData(FRONT_RIGHT, found(frontRight));
        telemetry.addData(BACK_RIGHT, found(backRight));
        telemetry.addData(SHOOTER, found(shooter));
        telemetry.addData(ARM_SERVO_1, servoStatus(arm1, ARM_SERVO_1));
        telemetry.addData(ARM_SERVO_2, servoStatus(arm2, ARM_SERVO_2));
        telemetry.addData(TURRET_SERVO_1, servoStatus(turret1, TURRET_SERVO_1));
        telemetry.addData(TURRET_SERVO_2, servoStatus(turret2, TURRET_SERVO_2));
        telemetry.addData(INTAKE + " / " + INDEXER, TEST_INTAKE_INDEXER
                ? found(intake) + " / " + found(indexer) : "prueba apagada");
        telemetry.addData(HOOD_SERVO, TEST_HOOD ? servoStatus(hood, HOOD_SERVO) : "prueba apagada");
        telemetry.addData("prism", prismStatus);
        telemetry.addData("pinpoint", odometry == null ? "apagado (USE_ODOMETRY)" : odometry.getStatusName());
        telemetry.addData("huskylens", vision == null ? "apagado (USE_HUSKYLENS)"
                : vision.isConnected() ? "OK" : "NO RESPONDE");
        telemetry.update();
    }

    private String servoStatus(DegreeServo servo, String name) {
        return servo != null ? "OK" : DeviceCheck.whyNoServo(hardwareMap, name);
    }

    private static String found(Object device) {
        return device == null ? "NO ENCONTRADO" : "OK";
    }
}
