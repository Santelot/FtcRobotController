package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;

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

import java.util.ArrayList;
import java.util.List;

import static org.firstinspires.ftc.teamcode.RobotConfig.*;

/*
 * "Robot Nuevo TeleOp" - every function of the new robot on ONE Xbox controller (gamepad 1).
 * Layout follows DSIM (Offset Robotics) BIOBUZZ defaults: left stick drives, right stick turns,
 * RT/A fire, LT/B intake, Y flips the front. DSIM's turret and hood aim themselves, so ours (manual)
 * go on buttons DSIM's BIOBUZZ map leaves free. The ramp is on the D-pad (team's choice).
 *
 *   Drive forward/back + strafe ........ Left stick
 *   Turn ............................... Right stick (left/right)
 *   Shoot: shooter wheel on (hold) ..... RT or A   (spins up gently; LEDs green = ready)
 *                                        once at speed, intake + indexer feed at 100% (FEED_POWER)
 *   Intake pollen (hold) ............... LT or B   (intake + indexer)
 *   Release stuck pollen (hold) ........ X         (intake + indexer both reversed)
 *   Ramp down / up (hold) .............. D-pad DOWN / UP   (zero = raised)
 *   Turret left / right (hold) ......... D-pad LEFT / RIGHT
 *   Turret back to center (hold) ....... Right stick CLICK
 *   Hood up / down (hold) .............. RB / LB
 *   Flip front (press) ................. Y         (as in DSIM: the back becomes the front)
 *   Slow mode on/off (press) ........... Left stick CLICK
 *   Stop shooter + intake (hold) ....... BACK
 *
 * GENTLE BY DESIGN (new robot)
 *   - Drive and intake speed up gradually; letting go of a stick stops the wheels at once.
 *   - Servos work in DEGREES from their ZERO (DegreeServo). POSITION limits and STRENGTH (speed)
 *     are separate settings in RobotConfig.
 *   - Turret: both servos drive ONE gear -> always the SAME direction, target, speed and limits.
 *   - Ramp: both arm servos always get the same target and the same (shared) limits.
 *   - Intake + indexer: always the exact same power at the same moment (opposite directions
 *     come from RobotConfig), through one method: setIntakePair().
 *   - Hood: only between 0 and 90 deg (1/4 turn), never past ZERO toward the frame.
 *   - The shooter ramps up and coasts down; it never brakes hard.
 *   - A pair (ramp, turret) is never moved if one of its two servos is missing.
 *
 * INIT: every servo goes to its ZERO (the calibrated start pose) as soon as INIT is pressed.
 * SAFETY LOCK: after PLAY the wheels stay off until all sticks read centered (STICK_CENTERED).
 * The "Control" telemetry line shows what the controller really sends; "Prueba de Control"
 * shows every input in detail.
 */
@Disabled  // hidden on the Driver Hub (11 Dec 2026)
@TeleOp(name = "Robot Nuevo TeleOp", group = "Robot Nuevo")
public class NewRobotTeleOp extends LinearOpMode {

    // ---------------- Drive ----------------
    public static final double MAX_DRIVE_POWER = 0.80;   // raise toward 1.0 once the team is comfortable
    public static final double SLOW_DRIVE_POWER = 0.30;  // slow mode (left stick click)
    public static final double DRIVE_ACCEL_PER_S = 2.5;  // how fast power may grow (0 -> 0.7 in ~0.3 s)
    public static final double STICK_DEADZONE = 0.05;
    // SAFETY LOCK: driving stays OFF after PLAY until every stick reads centered (below this).
    // A controller the Driver Hub reads wrongly (a stick stuck off-center) then can't drive the robot.
    public static final double STICK_CENTERED = 0.15;
    public static final double STRAFE_CORRECTION = 1.1;  // mecanum strafes a bit weaker than it drives

    // ---------------- Intake + indexer ----------------
    public static final double INTAKE_POWER = 0.40;      // LT / B
    public static final double RELEASE_POWER = 0.40;     // X (reverse)
    public static final double INTAKE_ACCEL_PER_S = 2.0;
    // FEED: while RT/A is held AND the shooter is at speed, intake + indexer go to this power to
    // push the stored pollen into the shooter with punch. The rest of the time they stay at
    // INTAKE_POWER, so pollen is stored instead of being sent straight to the shooter.
    public static final double FEED_POWER = 1.00;

    // ---------------- Shooter ----------------
    public static final double SHOOTER_POWER = 0.80;     // tune once the robot shoots real pollen
    public static final double SHOOTER_RAMP_S = 1.0;     // 0 -> SHOOTER_POWER (and back down) in this time
    public static final double SHOOTER_SETTLE_S = 0.5;   // extra wait after the ramp before "ready"
    // "At speed" comes from the shooter ENCODER: ready = at least this fraction of the steady
    // speed it reached at full power. After each shot the wheel slows; the feed pauses until it
    // is back above this, so every pollen leaves at about the same speed.
    public static final double SHOOTER_READY_FRACTION = 0.95;
    public static final double SHOOTER_MIN_VELOCITY = 100; // ticks/s; below this the encoder is treated as unplugged
    public static final double VELOCITY_FILTER = 0.3;      // 0-1: smoothing of the speed reading (lower = smoother)
    // The remembered steady speed eases down by this fraction per second, so one noisy high
    // reading (or a weaker battery) can't leave the feed waiting for a speed it won't reach again.
    public static final double STEADY_DECAY_PER_S = 0.05;

    // ---------------- Hardware ----------------
    private DcMotorEx frontLeft, backLeft, frontRight, backRight, shooter, intake, indexer;
    private DegreeServo arm1, arm2, turret1, turret2, hood;
    private StatusLights lights;
    private Odometry odometry;   // null while USE_ODOMETRY is false
    private TagVision vision;    // null while USE_HUSKYLENS is false

    private boolean driveOk, armOk, turretOk, hoodOk, intakeOk, shooterOk;
    private final List<String> missing = new ArrayList<>();

    // ---------------- State ----------------
    private final double[] wheelPower = new double[4];   // FL, BL, FR, BR (after the ramp)
    private double intakePower = 0;  // shared by intake AND indexer
    private boolean shooterOn = false;
    private double shooterPower = 0;
    private final ElapsedTime shooterAtPowerTimer = new ElapsedTime();
    private double shooterVelocity = 0;       // filtered |ticks/s|
    private double shooterSteadyVelocity = 0; // highest filtered speed reached at full power
    private boolean feeding = false;
    private boolean frontFlipped = false, slowMode = false;
    private boolean driveArmed = false; // see STICK_CENTERED
    private boolean lastY = false, lastL3 = false, lastDUp = false, lastDDown = false;
    private ArmControl arm; // ramp positions ZERO / P1 / P2 (added 11 Dec 2026)
    private IndexerBackoff backoff; // RT/A pressed: pair turns outward first (added 11 Dec 2026)

    // ---------------- Controls (DSIM layout) - every button is read ONLY here ----------------
    private static final double TRIGGER_PRESSED = 0.35; // DSIM's trigger threshold
    private boolean shootHeld()    { return gamepad1.right_trigger > TRIGGER_PRESSED || gamepad1.a; }
    private boolean intakeHeld()   { return gamepad1.left_trigger > TRIGGER_PRESSED || gamepad1.b; }
    private boolean releaseHeld()  { return gamepad1.x; }
    private boolean rampDownHeld() { return gamepad1.dpad_down; }
    private boolean rampUpHeld()   { return gamepad1.dpad_up; }
    private boolean turretLeftHeld()  { return gamepad1.dpad_left; }
    private boolean turretRightHeld() { return gamepad1.dpad_right; }
    private boolean turretCenterHeld() { return gamepad1.right_stick_button; }
    private boolean hoodUpHeld()   { return gamepad1.right_bumper; }
    private boolean hoodDownHeld() { return gamepad1.left_bumper; }
    private boolean flipFrontButton() { return gamepad1.y; }
    private boolean slowModeButton()  { return gamepad1.left_stick_button; }
    private boolean stopAllHeld()  { return gamepad1.back; }

    @Override
    public void runOpMode() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        initHardware();

        // INIT: every servo to its ZERO (calibrated start pose). Only complete pairs.
        if (armOk) { arm = new ArmControl(arm1, arm2); arm.holdZero(); }
        if (turretOk) { turret1.holdZero(); turret2.holdZero(); }
        if (hoodOk) hood.holdZero();

        while (opModeInInit()) {
            if (odometry != null) odometry.update();
            lights.update(chooseLights(false));
            telemetry.addLine("ROBOT NUEVO TELEOP - servos en su CERO. Robot quieto mientras esta en INIT.");
            showControls();
            telemetry.addData("Control", controllerLine());
            if (!sticksCentered()) telemetry.addLine(">> OJO: un stick NO esta en el centro. El manejo se queda bloqueado hasta que lo este.");
            showMissing();
            telemetry.update();
            sleep(50);
        }
        if (isStopRequested()) {
            stopEverything();
            return;
        }

        if (armOk) arm.goTo(ArmControl.Position.P1); // resting position during the match
        ElapsedTime loopTimer = new ElapsedTime();
        while (opModeIsActive()) {
            double dt = Math.min(loopTimer.seconds(), 0.1); // cap: a slow loop never makes a big jump
            loopTimer.reset();

            boolean stopAll = stopAllHeld();

            drive(dt);
            updateArm(dt);
            updateTurret(dt);
            updateHood(dt);
            updateShooter(dt, stopAll);
            updateIntake(dt, stopAll);
            updateSensors();

            lights.update(chooseLights(stopAll)); // GO EASY lights: sent only on a state change
            showTelemetry(stopAll);
        }

        stopEverything();
    }

    // =====================================================================================
    // Setup
    // =====================================================================================
    private void initHardware() {
        frontLeft = motor(FRONT_LEFT, FRONT_LEFT_DIR, DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft = motor(BACK_LEFT, BACK_LEFT_DIR, DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight = motor(FRONT_RIGHT, FRONT_RIGHT_DIR, DcMotor.ZeroPowerBehavior.BRAKE);
        backRight = motor(BACK_RIGHT, BACK_RIGHT_DIR, DcMotor.ZeroPowerBehavior.BRAKE);
        shooter = motor(SHOOTER, SHOOTER_DIR, DcMotor.ZeroPowerBehavior.FLOAT); // flywheel coasts
        intake = motor(INTAKE, INTAKE_DIR, DcMotor.ZeroPowerBehavior.FLOAT);
        indexer = motor(INDEXER, INDEXER_DIR, DcMotor.ZeroPowerBehavior.FLOAT);

        DegreeServo[] arm = RobotServos.armPair(hardwareMap);
        DegreeServo[] turret = RobotServos.turretPair(hardwareMap);
        arm1 = found(arm[0], ARM_SERVO_1);
        arm2 = found(arm[1], ARM_SERVO_2);
        turret1 = found(turret[0], TURRET_SERVO_1);
        turret2 = found(turret[1], TURRET_SERVO_2);
        hood = found(RobotServos.hood(hardwareMap), HOOD_SERVO);

        driveOk = frontLeft != null && backLeft != null && frontRight != null && backRight != null;
        armOk = arm1 != null && arm2 != null;
        turretOk = turret1 != null && turret2 != null;
        hoodOk = hood != null;
        intakeOk = intake != null && indexer != null; // never run one without the other
        shooterOk = shooter != null;

        lights = new StatusLights(hardwareMap);
        if (!lights.isResponding()) missing.add("prism: " + lights.diagnostics());

        if (USE_HUSKYLENS) {
            vision = new TagVision(hardwareMap);
            if (!vision.isConnected()) missing.add("huskylens (no responde)");
        }
        if (USE_ODOMETRY) {
            odometry = new Odometry(hardwareMap); // zeroes + calibrates: robot must be still
            if (!odometry.isConnected()) missing.add("pinpoint");
        }
    }

    private DcMotorEx motor(String name, DcMotorSimple.Direction dir, DcMotor.ZeroPowerBehavior zpb) {
        DcMotorEx m = hardwareMap.tryGet(DcMotorEx.class, name);
        if (m == null) {
            missing.add(name);
            return null;
        }
        m.setDirection(dir);
        m.setZeroPowerBehavior(zpb);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // plain power; encoders are still read
        m.setPower(0);
        return m;
    }

    private DegreeServo found(DegreeServo s, String name) {
        if (s == null) missing.add(DeviceCheck.whyNoServo(hardwareMap, name));
        return s;
    }

    // =====================================================================================
    // Drive (mecanum, robot-centric)
    // =====================================================================================
    private void drive(double dt) {
        if (!driveOk) return;

        if (!driveArmed) { // safety lock: wait until the sticks are really centered
            driveArmed = sticksCentered();
            if (!driveArmed) {
                for (int i = 0; i < 4; i++) wheelPower[i] = 0;
                frontLeft.setPower(0);
                backLeft.setPower(0);
                frontRight.setPower(0);
                backRight.setPower(0);
                return;
            }
        }

        if (flipFrontButton() && !lastY) frontFlipped = !frontFlipped;
        lastY = flipFrontButton();
        if (slowModeButton() && !lastL3) slowMode = !slowMode;
        lastL3 = slowModeButton();

        double y = deadzone(-gamepad1.left_stick_y);                    // forward +
        double x = deadzone(gamepad1.left_stick_x) * STRAFE_CORRECTION; // right +
        double rx = deadzone(gamepad1.right_stick_x);                   // turn right +
        if (frontFlipped) { // DSIM "flip front": the back of the robot is now the front
            y = -y;
            x = -x;
        }

        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);
        double max = slowMode ? SLOW_DRIVE_POWER : MAX_DRIVE_POWER;
        double[] target = {
                (y + x + rx) / denominator * max,   // front left
                (y - x + rx) / denominator * max,   // back left
                (y - x - rx) / denominator * max,   // front right
                (y + x - rx) / denominator * max    // back right
        };

        double step = DRIVE_ACCEL_PER_S * dt;
        for (int i = 0; i < 4; i++) wheelPower[i] = ramp(wheelPower[i], target[i], step);

        frontLeft.setPower(wheelPower[0]);
        backLeft.setPower(wheelPower[1]);
        frontRight.setPower(wheelPower[2]);
        backRight.setPower(wheelPower[3]);
    }

    // =====================================================================================
    // Arm, turret, hood - in DEGREES from the start pose. Holding a button moves the target at
    // the mechanism's speed (STRENGTH); DegreeServo keeps it inside its limits (POSITION).
    // Both servos of a pair always get the same target in mechanism degrees.
    // =====================================================================================
    /** The flower RAMP (arm servos). Zero = raised; positive degrees = lowered. */
    private void updateArm(double dt) {
        if (!armOk) return;
        if (rampDownHeld() && !lastDDown) arm.stepDown(); // P1 -> P2
        if (rampUpHeld() && !lastDUp) arm.stepUp();       // P2 -> P1 (never back to ZERO)
        lastDDown = rampDownHeld();
        lastDUp = rampUpHeld();
        arm.update(dt);
    }

    private void updateTurret(double dt) {
        if (!turretOk) return;
        double step = TURRET_SPEED_DEG_S * dt;
        if (turretLeftHeld()) turret1.nudge(step);    // left = positive
        if (turretRightHeld()) turret1.nudge(-step);
        if (turretCenterHeld()) turret1.setTarget(0); // glides back at the set speed
        turret2.setTarget(turret1.getTarget()); // same target, same direction: they share one gear
        turret1.update(dt);
        turret2.update(dt);
    }

    private void updateHood(double dt) {
        if (!hoodOk) return;
        double step = HOOD_SPEED_DEG_S * dt;
        if (hoodUpHeld()) hood.nudge(step);    // up, max HOOD_MAX_DEG (90 = 1/4 turn)
        if (hoodDownHeld()) hood.nudge(-step); // never below 0 = never past ZERO toward the frame
        hood.update(dt);
    }

    // =====================================================================================
    // Intake + indexer (mechanically bound pair)
    // =====================================================================================
    private void updateIntake(double dt, boolean stopAll) {
        if (!intakeOk) return;
        double target = 0;
        feeding = false;
        if (backoff == null) backoff = new IndexerBackoff(indexer);
        backoff.update(shootHeld() && !stopAll);
        if (!stopAll) {
            if (releaseHeld() && !intakeHeld()) {
                target = -RELEASE_POWER;              // unjam always wins
            } else if (backoff.active()) {
                target = -INDEXER_BACKOFF_POWER;      // shoot just pressed: pull pollen off the shooter
            } else if (shootHeld() && backoff.done() && shooterReady()) {
                target = FEED_POWER;                  // RT held + shooter at speed: full punch
                feeding = true;
            } else if (intakeHeld() && !releaseHeld()) {
                target = INTAKE_POWER;                // normal intake: stores pollen
            }
        }
        intakePower = ramp(intakePower, target, INTAKE_ACCEL_PER_S * dt);
        setIntakePair(intakePower);
    }

    /** The ONLY place the pair gets power: same value, same moment. Directions come from RobotConfig. */
    private void setIntakePair(double power) {
        intake.setPower(power);
        indexer.setPower(power);
    }

    // =====================================================================================
    // Shooter
    // =====================================================================================
    private void updateShooter(double dt, boolean stopAll) {
        shooterOn = shootHeld() && !stopAll; // DSIM fire: held = on, released = coasts down
        if (!shooterOk) return;

        double target = shooterOn ? SHOOTER_POWER : 0;
        double step = SHOOTER_POWER / SHOOTER_RAMP_S * dt; // same gentle ramp up AND down
        double before = shooterPower;
        if (Math.abs(target - shooterPower) <= step) shooterPower = target;
        else shooterPower += Math.signum(target - shooterPower) * step;
        if (shooterPower != before && shooterPower == target) shooterAtPowerTimer.reset();
        shooter.setPower(shooterPower); // at 0 the FLOAT setting lets the flywheel coast to a stop

        double v = Math.abs(shooter.getVelocity());
        shooterVelocity += VELOCITY_FILTER * (v - shooterVelocity);
        if (!shooterOn) {
            shooterSteadyVelocity = 0;              // learn it again on the next spin-up
        } else if (atFullPowerAndSettled()) {
            double eased = shooterSteadyVelocity * (1 - STEADY_DECAY_PER_S * dt);
            shooterSteadyVelocity = Math.max(eased, shooterVelocity);
        }
    }

    private boolean atFullPowerAndSettled() {
        return shooterPower >= SHOOTER_POWER && shooterAtPowerTimer.seconds() >= SHOOTER_SETTLE_S;
    }

    /** True if the encoder reports real speed; if not, "ready" falls back to the timer only. */
    private boolean shooterEncoderWorks() {
        return shooterSteadyVelocity >= SHOOTER_MIN_VELOCITY;
    }

    private boolean shooterReady() {
        if (!shooterOk || !shooterOn || !atFullPowerAndSettled()) return false;
        if (!shooterEncoderWorks()) return true; // no encoder signal: time-based, as before
        return shooterVelocity >= SHOOTER_READY_FRACTION * shooterSteadyVelocity;
    }

    // =====================================================================================
    // Sensors (next upgrades)
    // =====================================================================================
    private void updateSensors() {
        if (vision != null) vision.update();
        if (odometry != null) odometry.update(); // a reset button gets added when odometry is switched on
    }

    // =====================================================================================
    // Lights + telemetry
    // =====================================================================================
    private StatusLights.RobotState chooseLights(boolean stopAll) {
        if (stopAll) return StatusLights.RobotState.EMERGENCY_STOP;
        if (odometry != null && odometry.getHealth() == Odometry.Health.CALIBRATING)
            return StatusLights.RobotState.CALIBRATING;
        if (feeding) return StatusLights.RobotState.SHOOTING;
        if (shooterReady()) return StatusLights.RobotState.READY_TO_SHOOT;
        if (shooterOn && shooterOk) return StatusLights.RobotState.SPINNING_UP;
        if (sensorFault()) return StatusLights.RobotState.FAULT;
        if (vision != null && vision.isAligned()) return StatusLights.RobotState.TARGET_ALIGNED;
        if (vision != null && vision.hasTarget()) return StatusLights.RobotState.TARGET_VISIBLE;
        if (intakePower > 0.05) return StatusLights.RobotState.INTAKING;
        return isStarted() ? StatusLights.RobotState.DRIVING : StatusLights.RobotState.IDLE;
    }

    private boolean sensorFault() {
        if (vision != null && !vision.isConnected()) return true;
        return odometry != null && (odometry.getHealth() == Odometry.Health.FAULT
                || odometry.getHealth() == Odometry.Health.MISSING);
    }

    private void showTelemetry(boolean stopAll) {
        if (driveOk && !driveArmed) {
            telemetry.addLine(">> MANEJO BLOQUEADO: un stick no esta en el centro. Suelta los sticks.");
            telemetry.addLine(">> Si no se desbloquea, el Driver Hub lee mal el control: usa 'Prueba de Control'.");
        }
        if (stopAll) telemetry.addLine(">> BACK: SHOOTER E INTAKE DETENIDOS");
        telemetry.addData("Shooter (RT / A)", !shooterOk ? "NO CONFIGURADO"
                : String.format("%s  pot %.2f  vel %.0f / estable %.0f ticks/s%s",
                feeding ? "DISPARANDO" : shooterReady() ? "LISTO" : shooterOn ? "acelerando" : "apagado",
                shooterPower, shooterVelocity, shooterSteadyVelocity,
                shooterOn && atFullPowerAndSettled() && !shooterEncoderWorks() ? "  (SIN ENCODER: listo por tiempo)" : ""));
        telemetry.addData("Intake+indexer (LT/B, X)", !intakeOk ? "NO CONFIGURADO"
                : String.format("%.2f %s", intakePower, feeding ? "ALIMENTANDO SHOOTER" : intakePower > 0.05 ? "metiendo"
                : intakePower < -0.05 ? "soltando" : ""));
        telemetry.addData("Manejo", !driveOk ? "NO CONFIGURADO"
                : (slowMode ? "LENTO (L3)" : "normal") + (frontFlipped ? " | FRENTE INVERTIDO (Y)" : ""));
        telemetry.addData("Rampa (D-pad arr/ab)", armOk ? arm.describe() : "falta un servo: apagada");
        telemetry.addData("Torreta (D-pad izq/der)", turretOk ? deg(turret1) + " izq" : "falta un servo: apagada");
        telemetry.addData("Hood (RB/LB)", hoodOk ? deg(hood) + " arriba" : "NO CONFIGURADO");
        if (odometry != null) {
            telemetry.addData("Odometria", "X %.1f  Y %.1f in  %.0f deg  (%s)",
                    odometry.getX(DistanceUnit.INCH), odometry.getY(DistanceUnit.INCH),
                    odometry.getHeading(AngleUnit.DEGREES), odometry.getStatusName());
        }
        if (vision != null) {
            telemetry.addData("HuskyLens", !vision.isConnected() ? "NO RESPONDE"
                    : vision.hasTarget() ? "tag " + vision.getTargetId() + ", error " + vision.getErrorPx() + " px"
                    : "sin tag");
        }
        telemetry.addData("LEDs", StatusLights.describe(lights.getState()));
        telemetry.addData("Control", controllerLine());
        showMissing();
        telemetry.update();
    }

    private void showControls() {
        telemetry.addLine("Stick izq: manejar | Stick der: girar | Y: invertir frente | L3: lento");
        telemetry.addLine("RT/A: shooter (a velocidad alimenta solo) | LT/B: intake | X: soltar polen | BACK: parar");
        telemetry.addLine("D-pad ab/arr: rampa P1 <-> P2 | D-pad izq/der: torreta | R3: torreta al centro");
        telemetry.addLine("RB/LB: hood arriba/abajo");
    }

    private void showMissing() {
        if (missing.isEmpty()) return;
        StringBuilder sb = new StringBuilder("FALTAN EN LA CONFIGURACION: ");
        for (int i = 0; i < missing.size(); i++) sb.append(i == 0 ? "" : ", ").append(missing.get(i));
        telemetry.addLine(sb.toString());
    }

    // =====================================================================================
    // Helpers
    // =====================================================================================
    /**
     * Gentle change toward target: speeding up is limited to maxStep per loop; slowing down
     * or stopping happens at once; reversing first stops, then speeds up gently.
     */
    private static double ramp(double current, double target, double maxStep) {
        if (current * target < 0) current = 0;                       // reversing: stop first
        if (Math.abs(target) <= Math.abs(current)) return target;    // slowing down: immediate
        return current + Range.clip(target - current, -maxStep, maxStep);
    }

    private boolean sticksCentered() {
        return Math.abs(gamepad1.left_stick_x) < STICK_CENTERED
                && Math.abs(gamepad1.left_stick_y) < STICK_CENTERED
                && Math.abs(gamepad1.right_stick_x) < STICK_CENTERED;
    }

    /** One line with what the controller is really sending: the first thing to check. */
    private String controllerLine() {
        String type;
        try {
            type = gamepad1.type().toString();
        } catch (RuntimeException e) {
            type = "?";
        }
        return String.format("%s | izq %+.2f/%+.2f | der X %+.2f | LT %.2f RT %.2f", type,
                gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x,
                gamepad1.left_trigger, gamepad1.right_trigger);
    }

    private static double deadzone(double v) {
        return Math.abs(v) < STICK_DEADZONE ? 0 : v;
    }

    /** "current deg (limit min..max)" for telemetry. */
    private static String deg(DegreeServo s) {
        return String.format("%+.0f deg (limite %.0f..%.0f)", s.getCurrent(), s.getMinDeg(), s.getMaxDeg());
    }

    private void stopEverything() {
        DcMotorEx[] all = {frontLeft, backLeft, frontRight, backRight, shooter, intake, indexer};
        for (DcMotorEx m : all) if (m != null) m.setPower(0);
        if (lights != null) lights.show(StatusLights.RobotState.IDLE); // don't leave a state lit
    }
}
