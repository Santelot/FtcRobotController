package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import static org.firstinspires.ftc.teamcode.RobotConfig.*;

/*
 * STREAMLINED COMPETITION TELEOP (12 Dec 2026) - "Final Biobuzz Dec11 BLUE / RED".
 * Fixed numbers only: no shot map, no live tuning, the field position is NEVER used by the
 * turret / shooter / hood. Odometry (Pinpoint heading) is used ONLY for field-oriented driving.
 *
 * DRIVER 1 (gamepad1): left stick drive (field), right stick turn, L3 slow, A = "forward" is where
 *                      the robot faces now (robot facing AWAY from the drivers).
 * DRIVER 2 (gamepad2): B = next fixed spot (F6 -> F1 -> D6; red A1 -> A6 -> C1), sets turret angle.
 *                      RT (hold) = shoot with the spot's speed + hood.
 *                      RB (hold) = shoot at 1300, hood 11.   LB (hold) = shoot at 1175, hood 0.
 *                      LT = intake (ignored while shooting). X = release / unjam.
 *                      D-pad <- / -> = turret 1 deg per press (max 20), R3 = back to the spot angle.
 *                      D-pad up / down = ramp P1 / P2. BACK = stop shooter + intake.
 * One controller only: hold START + BACK 5 s on it -> everything on that controller (again: back).
 *
 * FEED RULE (the only one): the intake / indexer push pollen into the flywheel ONLY while a shoot
 * button is held AND the flywheel is within SHOOTER_READY_TOL_TPS of its target (steady 0.1 s).
 * Below speed they STOP (brake) at once.
 */
public abstract class SimpleTeleOp extends LinearOpMode {

    protected abstract TagVision.Alliance programAlliance();

    // ---------------- Fixed spots (turret in REAL degrees, + = left) ----------------
    public static final String[] SPOT_BLUE = {"F6", "F1", "D6"};
    public static final String[] SPOT_RED  = {"A1", "A6", "C1"};
    public static final double[] SPOT_TURRET_DEG = {-45.0, +45.0, -6.7};  // 12 Dec: D6 6.7 deg RIGHT (ball hits the ceiling, stays in)
    public static final double[] SPOT_SPEED_TPS  = {1127, 1300, 1150};
    public static final double[] SPOT_HOOD_DEG   = {9.9, 11.0, 0.0};
    public static final double RB_SPEED_TPS = 1300, RB_HOOD_DEG = 11;
    public static final double LB_SPEED_TPS = 1175, LB_HOOD_DEG = 0;
    public static final double NUDGE_MAX_DEG = 20;

    // ---------------- Powers ----------------
    public static final double FEED_POWER = 0.75;
    public static final double INTAKE_POWER = 0.40;
    public static final double RELEASE_POWER = 0.40;
    public static final double MAX_DRIVE_POWER = 1.0, SLOW_DRIVE_POWER = 0.30;
    public static final double STRAFE_CORRECTION = 1.1, DEADZONE = 0.05;

    // ---- 12 Dec: flight recorder (every loop while a shoot button is held) ----
    private final StringBuilder log = new StringBuilder("t,spot,target,vel,power,volts,ready,feeding,loop_ms,drive_pow\n");
    private final ElapsedTime matchClock = new ElapsedTime();
    private double minVolts = 99, maxLoopMs = 0, lastLoopMs = 0;
    private int encDrops = 0;
    private String logFile = "";

    private DcMotorEx fl, bl, fr, br, shooter, intake, indexer;
    private DegreeServo turret1, turret2, hood;
    private ArmControl arm;
    private ShooterController shooterCtl;
    private IndexerBackoff backoff;
    private StatusLights lights;
    private Odometry odometry;
    private TagVision.Alliance alliance;

    private int spot = 2;            // 0 F6, 1 F1, 2 D6 (start: straight ahead)
    private double nudge = 0;        // driver 2 D-pad, real deg
    private double headingZeroRad = 0;
    private boolean slow = false, feeding = false, shooting = false;
    private double target = 0, hoodTarget = 0, intakePower = 0;
    private int singlePad = 0;
    private boolean feedLock = false;                 // 12 Dec: waiting for the wheel to recover

    // ---- 12 Dec (match logs): the Pinpoint's I2C sometimes errors and FROZE this loop ~0.3 s while the
    // intake kept feeding. All I2C (Pinpoint + Prism LEDs) now runs in this background thread; the
    // control loop only reads the cached values, so an I2C hiccup can never stall shooting / feeding.
    private volatile boolean ioRun = false, odoReady = false;
    private volatile double odoHeadingRad = 0;
    private volatile StatusLights.RobotState wantLights = StatusLights.RobotState.DRIVING;
    private volatile int i2cSlow = 0;                 // background reads that took > 100 ms
    private Thread io;

    private void startIo() {
        ioRun = true;
        io = new Thread(() -> {
            ElapsedTime t = new ElapsedTime();
            while (ioRun) {
                t.reset();
                try {
                    odometry.update();
                    odoReady = odometry.getHealth() == Odometry.Health.READY;
                    if (odoReady) odoHeadingRad = odometry.getHeading(AngleUnit.RADIANS);
                    lights.update(wantLights);   // only sends on a state change
                } catch (Exception e) {
                    odoReady = false;
                }
                if (t.seconds() > 0.1) i2cSlow++;
                try { Thread.sleep(10); } catch (InterruptedException e) { return; }
            }
        });
        io.setDaemon(true);
        io.start();
    }

    private void stopIo() {
        ioRun = false;
        if (io != null) try { io.join(500); } catch (InterruptedException ignored) { }
    }
    private final ElapsedTime recover = new ElapsedTime();
    private final ElapsedTime combo1 = new ElapsedTime(), combo2 = new ElapsedTime();
    private boolean c1 = false, c2 = false, c1Done = false, c2Done = false;
    private boolean lastB, lastL, lastR, lastA, lastL3, lastUp, lastDown;

    private Gamepad drv() { return singlePad == 2 ? gamepad2 : gamepad1; }
    private Gamepad ops() { return singlePad == 1 ? gamepad1 : gamepad2; }

    @Override
    public void runOpMode() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        alliance = programAlliance();
        fl = motor(FRONT_LEFT, FRONT_LEFT_DIR, DcMotor.ZeroPowerBehavior.BRAKE);
        bl = motor(BACK_LEFT, BACK_LEFT_DIR, DcMotor.ZeroPowerBehavior.BRAKE);
        fr = motor(FRONT_RIGHT, FRONT_RIGHT_DIR, DcMotor.ZeroPowerBehavior.BRAKE);
        br = motor(BACK_RIGHT, BACK_RIGHT_DIR, DcMotor.ZeroPowerBehavior.BRAKE);
        shooter = motor(SHOOTER, SHOOTER_DIR, DcMotor.ZeroPowerBehavior.FLOAT);
        intake = motor(INTAKE, INTAKE_DIR, DcMotor.ZeroPowerBehavior.BRAKE);
        indexer = motor(INDEXER, INDEXER_DIR, DcMotor.ZeroPowerBehavior.BRAKE);
        if (shooter != null) shooterCtl = new ShooterController(shooter, hardwareMap);
        if (intake != null && indexer != null) backoff = new IndexerBackoff(indexer);
        DegreeServo[] t = RobotServos.turretPair(hardwareMap);
        turret1 = t[0];
        turret2 = t[1];
        hood = RobotServos.hood(hardwareMap);
        DegreeServo[] a = RobotServos.armPair(hardwareMap);
        if (a[0] != null && a[1] != null) { arm = new ArmControl(a[0], a[1]); arm.holdZero(); }
        if (turretOk()) { turret1.holdZero(); turret2.holdZero(); }
        if (hood != null) hood.holdZero();
        lights = new StatusLights(hardwareMap);

        // Heading for field driving. After an autonomous: keep the Pinpoint's count; "forward" =
        // away from our drivers (BLUE faces -X = 180, RED faces +X = 0).
        boolean handoff = FieldMap.handoffAvailable() && FieldMap.handoffAlliance() == alliance;
        odometry = new Odometry(hardwareMap, !handoff);
        if (handoff) {
            double away = alliance == TagVision.Alliance.RED ? 0 : 180;
            headingZeroRad = Math.toRadians(FieldMap.wrapDeg(away - FieldMap.handoffOrigin()[2]));
        }

        while (opModeInInit()) {
            odometry.update();
            lights.update(alliance == TagVision.Alliance.RED ? StatusLights.RobotState.ALLIANCE_RED
                    : StatusLights.RobotState.ALLIANCE_BLUE);
            telemetry.addData("ALIANZA", alliance == TagVision.Alliance.RED ? "ROJA" : "AZUL");
            telemetry.addLine(handoff ? "Heading del autonomo (no mover)" : "Robot QUIETO, viendo HACIA AFUERA de los drivers");
            telemetry.addLine("Piloto 2: asigna su control con START + B");
            telemetry.update();
            sleep(50);
        }
        if (isStopRequested()) { stopAll(); return; }
        FieldMap.consumeHandoff();
        if (arm != null) arm.goTo(ArmControl.Position.P1);

        startIo();
        ElapsedTime loop = new ElapsedTime();
        matchClock.reset();
        while (opModeIsActive()) {
            lastLoopMs = loop.seconds() * 1000;
            double dt = Math.min(loop.seconds(), 0.1);
            loop.reset();
            controllerMode();
            drive();
            turretAndHood(dt);
            shooterAndFeed(dt);
            if (arm != null) {
                if (ops().dpad_down && !lastDown) arm.goTo(ArmControl.Position.P2);
                if (ops().dpad_up && !lastUp) arm.goTo(ArmControl.Position.P1);
                lastDown = ops().dpad_down;
                lastUp = ops().dpad_up;
                arm.update(dt);
            }
            wantLights = (feeding ? StatusLights.RobotState.SHOOTING
                    : shooting && shooterCtl != null && shooterCtl.ready() ? StatusLights.RobotState.READY_TO_SHOOT
                    : shooting ? StatusLights.RobotState.SPINNING_UP
                    : intakePower > 0.05 ? StatusLights.RobotState.INTAKING : StatusLights.RobotState.DRIVING);   // sent by the io thread
            record();
            show();
        }
        stopIo();
        stopAll();
        saveLog();
    }

    private void record() {
        if (shooterCtl == null) return;
        minVolts = Math.min(minVolts, shooterCtl.getVolts());
        if (!shooting) return;
        maxLoopMs = Math.max(maxLoopMs, lastLoopMs);
        double raw = shooter == null ? 0 : Math.abs(shooter.getVelocity());
        if (shooterCtl.getPower() > 0.3 && raw < 20) encDrops++;
        double dp = fl == null ? 0 : (Math.abs(fl.getPower()) + Math.abs(bl.getPower()) + Math.abs(fr.getPower()) + Math.abs(br.getPower())) / 4;
        if (log.length() < 3_000_000)
            log.append(String.format("%.3f,%d,%.0f,%.0f,%.3f,%.2f,%d,%d,%.1f,%.2f\n", matchClock.seconds(), spot, target, raw,
                    shooterCtl.getPower(), shooterCtl.getVolts(), shooterCtl.ready() ? 1 : 0, feeding ? 1 : 0, lastLoopMs, dp));
    }

    private void saveLog() {
        logFile = "/sdcard/FIRST/shooter_match_" + (System.currentTimeMillis() / 1000) + ".csv";
        try (java.io.FileWriter w = new java.io.FileWriter(logFile)) {
            w.write(log.toString());
        } catch (Exception e) {
            logFile = "";
        }
    }

    // ---------------- Driving (odometry heading only) ----------------
    private void drive() {
        if (fl == null || bl == null || fr == null || br == null) return;
        boolean field = odoReady;
        if (drv().a && !drv().start && !lastA && field) headingZeroRad = odoHeadingRad;
        lastA = drv().a;
        if (drv().left_stick_button && !lastL3) slow = !slow;
        lastL3 = drv().left_stick_button;
        double y = dz(-drv().left_stick_y), x = dz(drv().left_stick_x) * STRAFE_CORRECTION, rx = dz(drv().right_stick_x);
        if (field) {
            double h = odoHeadingRad - headingZeroRad;
            double rX = x * Math.cos(h) + y * Math.sin(h), rY = -x * Math.sin(h) + y * Math.cos(h);
            x = rX;
            y = rY;
        }
        double d = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0), k = slow ? SLOW_DRIVE_POWER : MAX_DRIVE_POWER;
        fl.setPower((y + x + rx) / d * k);
        bl.setPower((y - x + rx) / d * k);
        fr.setPower((y - x - rx) / d * k);
        br.setPower((y + x - rx) / d * k);
    }

    // ---------------- Turret + hood: fixed numbers ----------------
    private void turretAndHood(double dt) {
        Gamepad g = ops();
        if (g.b && !g.start && !lastB) { spot = (spot + 1) % 3; nudge = 0; }
        lastB = g.b;
        if (g.dpad_left && !lastL) nudge = Math.min(nudge + 1, NUDGE_MAX_DEG);
        if (g.dpad_right && !lastR) nudge = Math.max(nudge - 1, -NUDGE_MAX_DEG);
        lastL = g.dpad_left;
        lastR = g.dpad_right;
        if (g.right_stick_button) nudge = 0;
        if (turretOk()) {
            turret1.setSpeed(TURRET_TRACK_SPEED_DEG_S);
            turret2.setSpeed(TURRET_TRACK_SPEED_DEG_S);
            turret1.setTarget((SPOT_TURRET_DEG[spot] + nudge) / TURRET_REAL_PER_CMD);
            turret2.setTarget(turret1.getTarget());   // same target: one shared gear
            turret1.update(dt);
            turret2.update(dt);
        }
        hoodTarget = g.right_bumper ? RB_HOOD_DEG : g.left_bumper ? LB_HOOD_DEG : SPOT_HOOD_DEG[spot];
        if (hood != null) {
            hood.setTarget(hoodTarget);
            hood.update(dt);
        }
    }

    // ---------------- Shooter + the ONE feed rule ----------------
    private void shooterAndFeed(double dt) {
        Gamepad g = ops();
        boolean stop = g.back && !g.start;
        boolean rt = g.right_trigger > 0.35, rb = g.right_bumper, lb = g.left_bumper;
        shooting = (rt || rb || lb) && !stop;
        target = rb ? RB_SPEED_TPS : lb ? LB_SPEED_TPS : SPOT_SPEED_TPS[spot];
        // 12 Dec: pull the pollen back FIRST; the wheel only starts once it is clear (it jammed starting
        // against a pollen touching it).
        if (backoff != null) backoff.update(shooting);
        boolean clearing = backoff != null && backoff.active();
        if (shooterCtl != null) shooterCtl.update(shooting && !clearing ? target : 0, dt);

        feeding = false;
        double p = 0;
        if (intake != null && indexer != null && !stop) {
            if (g.x && !g.start) {
                p = -RELEASE_POWER;                                        // unjam
            } else if (shooting) {
                if (shooterCtl != null && shooterCtl.unjamming()) p = -RELEASE_POWER;   // JAM: pull pollen back
                else if (backoff.active()) p = -INDEXER_BACKOFF_POWER;     // pull pollen off the wheel
                else if (backoff.done() && shooterCtl != null && shooterCtl.ready() && wheelGate()) {
                    p = FEED_POWER;                                        // AT SPEED: feed
                    feeding = true;
                }                                                          // else: STOP, wait for speed
            } else if (g.left_trigger > 0.35) {
                p = INTAKE_POWER;                                          // intake (not while shooting)
            }
        }
        intakePower = p;
        if (intake != null && indexer != null) {
            intake.setPower(p);      // bound pair: same value, same moment
            indexer.setPower(p);
        }
    }

    /** One pollen at a time: false from the moment the raw speed drops until it is back and steady. */
    private boolean wheelGate() {
        double raw = Math.abs(shooter.getVelocity());
        if (raw < target - FEED_DROP_TPS) { feedLock = true; recover.reset(); return false; }
        if (feedLock) {
            if (raw < target - FEED_RECOVER_TPS) { recover.reset(); return false; }
            if (recover.seconds() < FEED_RECOVER_S) return false;
            feedLock = false;
        }
        return true;
    }

    // ---------------- Two drivers / one controller ----------------
    private void controllerMode() {
        boolean h1 = gamepad1.start && gamepad1.back, h2 = gamepad2.start && gamepad2.back;
        if (h1 && !c1) { combo1.reset(); c1Done = false; }
        if (h2 && !c2) { combo2.reset(); c2Done = false; }
        c1 = h1;
        c2 = h2;
        if (h1 && !c1Done && combo1.seconds() >= 5) { singlePad = singlePad == 1 ? 0 : 1; c1Done = true; }
        if (h2 && !c2Done && combo2.seconds() >= 5) { singlePad = singlePad == 2 ? 0 : 2; c2Done = true; }
    }

    private void show() {
        String name = (alliance == TagVision.Alliance.RED ? SPOT_RED : SPOT_BLUE)[spot];
        telemetry.addData("PUNTO (B)", "%s | torreta %+.0f grados reales (D-pad %+.0f) | hood %.1f",
                name, SPOT_TURRET_DEG[spot] + nudge, nudge, hoodTarget);
        telemetry.addData("Shooter", shooterCtl == null ? "NO CONFIGURADO"
                : (feeding ? "ALIMENTANDO | " : shooting ? "esperando velocidad | " : "apagado | ") + shooterCtl.describe());
        telemetry.addData("Registro", "min %.2f V | ciclo max %.0f ms | ATASCOS del shooter %d (se guarda al terminar)",
                minVolts, maxLoopMs, shooterCtl == null ? 0 : shooterCtl.jams());
        telemetry.addData("I2C lento (pinpoint/LEDs)", "%d veces (ya no frena el disparo)", i2cSlow);
        telemetry.addData("Manejo", (odoReady ? "CAMPO" : "ROBOT")
                + (slow ? " LENTO" : "") + (singlePad != 0 ? " | UN SOLO CONTROL " + singlePad : ""));
        telemetry.addLine("P1: manejar, A adelante, L3 lento | P2: B punto, RT/RB/LB disparar, LT intake, X soltar, D-pad torreta/rampa");
        telemetry.update();
    }

    private void stopAll() {
        for (DcMotorEx m : new DcMotorEx[]{fl, bl, fr, br, shooter, intake, indexer}) if (m != null) m.setPower(0);
    }

    private boolean turretOk() {
        return turret1 != null && turret2 != null;
    }

    private static double dz(double v) {
        return Math.abs(v) < DEADZONE ? 0 : v;
    }

    private DcMotorEx motor(String name, DcMotorSimple.Direction dir, DcMotor.ZeroPowerBehavior zpb) {
        DcMotorEx m = hardwareMap.tryGet(DcMotorEx.class, name);
        if (m == null) return null;
        m.setDirection(dir);
        m.setZeroPowerBehavior(zpb);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m.setPower(0);
        return m;
    }
}
