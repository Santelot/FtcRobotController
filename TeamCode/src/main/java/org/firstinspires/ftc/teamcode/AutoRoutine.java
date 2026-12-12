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
 * AutoRoutine - shared code for the match autonomous programs that SHOOT ("Auto Duo", "Auto Solo").
 *
 *   driveTo(forward, left) ... drive to a point in inches FROM THE START SPOT, robot-relative
 *                              (forward = the way the robot faces at the start, left = its left),
 *                              keeping the start heading. Measured with the Pinpoint (odometry only;
 *                              HuskyLens is off).
 *   fire() ................... aim the turret at our hive cell from the field position, hood + speed
 *                              from the SHOT MAP of "Final Biobuzz Dec11" (FieldTeleOp), indexer
 *                              back-off, spin up, then feed the preloaded pollen for FEED_S of
 *                              "ready + on target" time.
 *
 * The ALLIANCE IS THE PROGRAM: "... BLUE" / "... RED" (no button to forget). LEDs in INIT flow in
 * the alliance color. INIT: D-pad up/down = start delay 0-15 s. Robot STILL on its start spot.
 * Same rules as everywhere: servos to ZERO in INIT, ramp to P1 at PLAY, intake + indexer bound
 * (opposite, same power), both turret servos same target.
 */
public abstract class AutoRoutine extends LinearOpMode {

    // ---------------- Driving ----------------
    public static final double MAX_POWER = 0.50;
    public static final double MIN_POWER = 0.10;
    public static final double ACCEL_PER_S = 1.5;
    public static final double KP_DIST = 0.04;
    public static final double KP_HEADING = 0.015;
    public static final double DONE_DIST_IN = 0.75;
    public static final double DONE_HEADING_DEG = 2.0;
    public static final double SETTLE_S = 0.25;
    public static final double STEP_TIMEOUT_BASE_S = 2.0;   // + travel time at the program's top speed

    /** Top drive power for this program (Solo overrides it: slow and careful). */
    protected double maxPower() { return MAX_POWER; }

    /** Time limit for one move: generous, scaled to the top speed (~45 in/s at full power). */
    private double moveTimeout(double distIn) {
        return STEP_TIMEOUT_BASE_S + 1.5 * distIn / (45.0 * maxPower());
    }

    // ---------------- Firing ----------------
    public static final double FEED_S = 2.5;         // feeding time (ready + on target) for the preloads. TUNE
    public static final double FIRE_MAX_S = 11.0;    // fire() never lasts longer than this (12 Dec: was 9)
    public static final double REV_MIN_S = 1.5;      // 12 Dec: flywheel spins at least this long before the first feed
    public static final double READY_STEADY_S = 0.3; // 12 Dec: ...and must hold its speed this long before each feed
    public static final double FEED_POWER = 0.75;  // 12 Dec: was 1.0 (same as the TeleOp)
    public static final double ON_TARGET_DEG = 2.0;

    // ---------------- Per program ----------------
    /** Field pose {x, y, headingDeg} of the start spot for this alliance. */
    protected abstract double[] startPose(TagVision.Alliance a);

    /** The route: driveTo(...) and fire() calls. */
    protected abstract void route();

    /** BLUE or RED: fixed by the program. */
    protected abstract TagVision.Alliance programAlliance();

    /** One line for the INIT screen. */
    protected abstract String routeText(TagVision.Alliance a);

    // ---------------- Hardware / state ----------------
    protected DcMotorEx fl, bl, fr, br, shooter, intake, indexer;
    protected DegreeServo turret1, turret2, hood;
    protected ArmControl arm;
    protected Odometry odometry;
    protected FieldLocalizer localizer;
    protected ShooterController shooterCtl;
    protected IndexerBackoff backoff;
    protected StatusLights lights;
    protected TagVision.Alliance alliance = TagVision.Alliance.ANY;
    protected String step = "";
    private final double[] power = new double[4];
    private final ElapsedTime loopTimer = new ElapsedTime();
    private int startDelayS = 0;

    @Override
    public void runOpMode() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        fl = motor(FRONT_LEFT, FRONT_LEFT_DIR, DcMotor.ZeroPowerBehavior.BRAKE);
        bl = motor(BACK_LEFT, BACK_LEFT_DIR, DcMotor.ZeroPowerBehavior.BRAKE);
        fr = motor(FRONT_RIGHT, FRONT_RIGHT_DIR, DcMotor.ZeroPowerBehavior.BRAKE);
        br = motor(BACK_RIGHT, BACK_RIGHT_DIR, DcMotor.ZeroPowerBehavior.BRAKE);
        shooter = motor(SHOOTER, SHOOTER_DIR, DcMotor.ZeroPowerBehavior.FLOAT);
        intake = motor(INTAKE, INTAKE_DIR, DcMotor.ZeroPowerBehavior.BRAKE);   // 12 Dec: stop at once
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
        odometry = new Odometry(hardwareMap);  // zero + calibrate: robot STILL on the start spot
        localizer = new FieldLocalizer(odometry);

        alliance = programAlliance();
        boolean lastU = false, lastD = false;
        while (opModeInInit()) {
            odometry.update();
            if (gamepad1.dpad_up && !lastU) startDelayS = Math.min(15, startDelayS + 1);
            if (gamepad1.dpad_down && !lastD) startDelayS = Math.max(0, startDelayS - 1);
            lastU = gamepad1.dpad_up;
            lastD = gamepad1.dpad_down;
            localizer.setOrigin(startPose(alliance), alliance);
            lights.update(odometry.getHealth() == Odometry.Health.CALIBRATING ? StatusLights.RobotState.CALIBRATING
                    : alliance == TagVision.Alliance.RED ? StatusLights.RobotState.ALLIANCE_RED : StatusLights.RobotState.ALLIANCE_BLUE);
            telemetry.addLine("ROBOT QUIETO en su punto de inicio.");
            telemetry.addData("ALIANZA", ">>> %s <<< (la decide el programa)", alliance == TagVision.Alliance.RED ? "ROJA" : "AZUL");
            if (alliance != TagVision.Alliance.ANY) {
                double[] s = startPose(alliance);
                telemetry.addData("Inicio", "TILE %s", FieldMap.tileName(s[0], s[1]));
            }
            telemetry.addData("Ruta", routeText(alliance));
            telemetry.addData("Espera al inicio (D-pad arr/ab)", "%d s", startDelayS);
            telemetry.addData("Pinpoint", odometry.getStatusName());
            missing();
            telemetry.update();
            sleep(50);
        }
        if (isStopRequested()) { stopAll(); return; }

        FieldMap.startHandoff(alliance, startPose(alliance)); // the TeleOp continues from here
        playClock.reset();
        if (arm != null) arm.goTo(ArmControl.Position.P1);
        lights.show(StatusLights.RobotState.AUTONOMOUS);
        ElapsedTime delay = new ElapsedTime();
        loopTimer.reset();
        while (opModeIsActive() && delay.seconds() < startDelayS) {
            step = String.format("Esperando %.1f s", startDelayS - delay.seconds());
            tick();
        }
        autoClock.reset();
        if (opModeIsActive()) route();
        stopDrive();
        step = "TERMINADO";
        lights.show(StatusLights.RobotState.IDLE);
        while (opModeIsActive()) tick();
        saveAutoLog();
        stopAll();
    }

    // =====================================================================================
    // Building blocks for route()
    // =====================================================================================
    /** Drive to (forward, left) inches from the start spot, keeping the start heading. */
    protected void driveTo(double targetForward, double targetLeft) {
        if (!driveOk()) return;
        // 12 Dec: no odometry -> wheel encoders (relative to where the last move ENDED as commanded)
        if (odometry.getHealth() != Odometry.Health.READY) {
            driveByEncoders(targetForward - planF, targetLeft - planL);
            planF = targetForward;
            planL = targetLeft;
            return;
        }
        planF = targetForward;
        planL = targetLeft;
        double startDist = Math.hypot(targetForward - odometry.getX(DistanceUnit.INCH), targetLeft - odometry.getY(DistanceUnit.INCH));
        double timeoutS = moveTimeout(startDist);
        ElapsedTime timeout = new ElapsedTime(), settled = new ElapsedTime();
        boolean wasClose = false;
        while (opModeIsActive() && timeout.seconds() < timeoutS) {
            double dt = tick();
            if (odometry.getHealth() == Odometry.Health.FAULT) break; // lost odometry: stop here
            double x = odometry.getX(DistanceUnit.INCH), y = odometry.getY(DistanceUnit.INCH);
            double h = odometry.getHeading(AngleUnit.RADIANS);
            double ex = targetForward - x, ey = targetLeft - y;
            double eh = -Math.toDegrees(AngleUnit.normalizeRadians(h));  // target heading 0
            double dist = Math.hypot(ex, ey);
            boolean close = dist < DONE_DIST_IN && Math.abs(eh) < DONE_HEADING_DEG;
            if (close && !wasClose) settled.reset();
            wasClose = close;
            if (close && settled.seconds() >= SETTLE_S) break;
            double fwd = ex * Math.cos(h) + ey * Math.sin(h);
            double left = -ex * Math.sin(h) + ey * Math.cos(h);
            double speed = Range.clip(KP_DIST * dist, dist > DONE_DIST_IN ? MIN_POWER : 0, maxPower());
            double scale = dist > 1e-6 ? speed / dist : 0;
            setDrive(fwd * scale, -left * scale, Range.clip(-KP_HEADING * eh, -0.3, 0.3), dt);
            step = step.split(" \\|")[0] + String.format(" | faltan %.1f in", dist);
        }
        stopDrive();
        sleep(150);
    }

    // ---- 12 Dec: no-odometry support ----
    public static final double TICKS_PER_IN = AutoPark.TICKS_PER_REV / (Math.PI * AutoPark.WHEEL_DIAMETER_MM / 25.4);
    private double planF = 0, planL = 0;
    // 12 Dec: shot recorder for the autos (saved to /sdcard/FIRST/shooter_auto_<time>.csv at the end)
    private final StringBuilder autoLog = new StringBuilder("t,target,vel,power,volts,ready,feeding,unjam,lock\n");
    private final ElapsedTime autoClock = new ElapsedTime();

    private void saveAutoLog() {
        try (java.io.FileWriter w = new java.io.FileWriter("/sdcard/FIRST/shooter_auto_" + (System.currentTimeMillis() / 1000) + ".csv")) {
            w.write(autoLog.toString());
        } catch (Exception ignored) { }
    }   // where the route says the robot is (from the start, robot frame)

    /** Field pose the route assumes: start spot + the commanded moves (used when there is no odometry). */
    private double[] plannedPose() {
        double[] s = startPose(alliance);
        double h = Math.toRadians(s[2]);
        return new double[]{s[0] + planF * Math.cos(h) - planL * Math.sin(h),
                s[1] + planF * Math.sin(h) + planL * Math.cos(h), s[2]};
    }

    /** Robot pose for aiming: odometry if it works, else the planned pose. */
    private double[] shotPose() {
        return localizer.known() ? localizer.pose() : plannedPose();
    }

    private double[] shotTarget(double[] p) {
        return localizer.known() ? localizer.aimPoint() : FieldMap.cell(alliance, p[1] > 0);
    }

    private void driveByEncoders(double forwardIn, double leftIn) {
        int[] start = ticks();
        double strafeRightIn = -leftIn;
        double timeoutS = moveTimeout(Math.hypot(forwardIn, leftIn));
        ElapsedTime timeout = new ElapsedTime();
        while (opModeIsActive() && timeout.seconds() < timeoutS) {
            double dt = tick();
            int[] now = ticks();
            double dFl = now[0] - start[0], dBl = now[1] - start[1], dFr = now[2] - start[2], dBr = now[3] - start[3];
            double movedFwd = (dFl + dBl + dFr + dBr) / 4.0 / TICKS_PER_IN;
            double movedRight = (dFl - dBl - dFr + dBr) / 4.0 / TICKS_PER_IN / AutoPark.STRAFE_CORRECTION;
            double ef = forwardIn - movedFwd, er = strafeRightIn - movedRight;
            double dist = Math.hypot(ef, er);
            if (dist < DONE_DIST_IN) break;
            double speed = Range.clip(KP_DIST * dist, MIN_POWER, maxPower());
            setDrive(ef / dist * speed, er / dist * speed, 0, dt);
            step = step.split(" \\|")[0] + String.format(" | faltan %.1f in (encoders)", dist);
        }
        stopDrive();
        sleep(150);
    }

    private int[] ticks() {
        return new int[]{fl.getCurrentPosition(), bl.getCurrentPosition(),
                fr.getCurrentPosition(), br.getCurrentPosition()};
    }

    /** Aim, spin up and fire the preloaded pollen. */
    // ---- 12 Dec: FIXED shot (numbers proven in the TeleOp B spots) instead of the shot map ----
    protected final ElapsedTime playClock = new ElapsedTime();   // seconds since PLAY
    private double[] fixedShot = null;                            // {turret REAL deg (+ left), tps, hood}

    /** Fire with a fixed turret angle (REAL degrees, + = left), flywheel speed and hood. */
    protected void fireFixed(double turretRealDeg, double tps, double hoodDeg) {
        fixedShot = new double[]{turretRealDeg, tps, hoodDeg};
        fire();
        fixedShot = null;
    }

    /** Hold still (servos, telemetry alive) until this many seconds after PLAY. */
    protected void waitUntil(double secondsAfterPlay) {
        while (opModeIsActive() && playClock.seconds() < secondsAfterPlay) {
            step = String.format("Esperando hasta %.0f s (faltan %.1f s)", secondsAfterPlay, secondsAfterPlay - playClock.seconds());
            tick();
        }
    }

    protected void fire() {
        if (alliance == TagVision.Alliance.ANY || shooterCtl == null || backoff == null) {
            step = step + " (NO DISPARA: falta alianza o shooter/intake)";
            return;
        }
        ElapsedTime total = new ElapsedTime(), steady = new ElapsedTime();
        double fed = 0;
        boolean first = true, wasReady = false, lock = false;
        ElapsedTime recover = new ElapsedTime();
        while (opModeIsActive() && total.seconds() < FIRE_MAX_S && fed < FEED_S) {
            double dt = tick();
            boolean onTarget = aimTurret(dt);
            double[] sp = shotPose(), st = shotTarget(sp);
            double d = Math.hypot(st[0] - sp[0], st[1] - sp[1]);   // odometry or planned position
            double speed = fixedShot != null ? fixedShot[1] : FieldMap.interp(FieldTeleOp.SHOT_DIST_IN, FieldTeleOp.SHOT_SPEED_TPS, d);
            if (hood != null) hood.setTarget(fixedShot != null ? fixedShot[2] : FieldMap.interp(FieldTeleOp.SHOT_DIST_IN, FieldTeleOp.SHOT_HOOD_DEG, d));
            backoff.update(!first);   // first loop: "trigger pressed" edge on the next one
            shooterCtl.update(first || backoff.active() ? 0 : speed, dt);   // 12 Dec: wheel starts after the pull-back
            first = false;
            double p = 0;
            boolean feeding = false;
            boolean ready = shooterCtl.ready();
            if (ready && !wasReady) steady.reset();
            wasReady = ready;
            double raw = Math.abs(shooter.getVelocity());          // one pollen at a time (12 Dec)
            if (raw < speed - FEED_DROP_TPS) { lock = true; recover.reset(); }
            else if (lock && (raw < speed - FEED_RECOVER_TPS)) recover.reset();
            else if (lock && recover.seconds() >= FEED_RECOVER_S) lock = false;
            boolean revved = total.seconds() >= REV_MIN_S && ready && steady.seconds() >= READY_STEADY_S && !lock;
            if (autoLog.length() < 1_000_000)
                autoLog.append(String.format("%.3f,%.0f,%.0f,%.3f,%.2f,%d,%d,%d,%d\n", autoClock.seconds(), speed, raw,
                        shooterCtl.getPower(), shooterCtl.getVolts(), ready ? 1 : 0, (backoff.done() && revved && onTarget) ? 1 : 0,
                        shooterCtl.unjamming() ? 1 : 0, lock ? 1 : 0));
            if (shooterCtl.unjamming()) p = -INDEXER_BACKOFF_POWER;    // JAM: pull the pollen back (12 Dec)
            else if (backoff.active()) p = -INDEXER_BACKOFF_POWER;
            else if (backoff.done() && revved && onTarget) { p = FEED_POWER; feeding = true; fed += dt; }
            intake.setPower(p);       // bound pair: same value, same moment
            indexer.setPower(p);
            lights.update(feeding ? StatusLights.RobotState.SHOOTING
                    : shooterCtl.ready() ? StatusLights.RobotState.READY_TO_SHOOT : StatusLights.RobotState.SPINNING_UP);
            step = String.format("DISPARANDO a %.0f in | %s | alimentado %.1f/%.1f s", d, shooterCtl.describe(), fed, FEED_S);
        }
        shooterCtl.update(0, 0);
        intake.setPower(0);
        indexer.setPower(0);
        backoff.update(false);
        if (turretOk()) { turret1.setTarget(0); turret2.setTarget(0); }   // back to center for driving
        lights.show(StatusLights.RobotState.AUTONOMOUS);
    }

    // =====================================================================================
    // Helpers
    // =====================================================================================
    /** One loop: sensors, servos, hand-off, telemetry. Returns dt. */
    protected double tick() {
        double dt = Math.min(loopTimer.seconds(), 0.1);
        loopTimer.reset();
        odometry.update();
        if (arm != null) arm.update(dt);
        if (turretOk()) { turret2.setTarget(turret1.getTarget()); turret1.update(dt); turret2.update(dt); }
        if (hood != null) hood.update(dt);
        FieldMap.touchHandoff();
        telemetry.addLine(">> " + step);
        telemetry.addData("Alianza", alliance);
        if (localizer.known()) {
            double[] p = localizer.pose();
            telemetry.addData("Campo", "TILE %s | X %+.1f Y %+.1f in, %.0f grados", localizer.robotTileName(), p[0], p[1], p[2]);
        }
        telemetry.addData("Pinpoint", odometry.getStatusName());
        telemetry.update();
        return dt;
    }

    /** Turret at our hive cell + the measured correction. True when on target. */
    private boolean aimTurret(double dt) {
        if (!turretOk() || alliance == TagVision.Alliance.ANY) return false;
        double[] p = shotPose(), t = shotTarget(p);   // odometry, or the planned position (12 Dec)
        double d = Math.hypot(t[0] - p[0], t[1] - p[1]);
        double trim = FieldTeleOp.SHOT_TURRET_TRIM_DEG.length == FieldTeleOp.SHOT_DIST_IN.length
                ? FieldMap.turretTrimSign(p[0], t[0], t[1]) * FieldMap.interp(FieldTeleOp.SHOT_DIST_IN, FieldTeleOp.SHOT_TURRET_TRIM_DEG, d) : 0;
        double want = FieldMap.wrapDeg(Math.toDegrees(Math.atan2(t[1] - p[1], t[0] - p[0])) - p[2]) + trim;
        if (fixedShot != null) want = fixedShot[0] / TURRET_REAL_PER_CMD;   // fixed shot: real deg -> command
        turret1.setSpeed(TURRET_TRACK_SPEED_DEG_S);
        turret2.setSpeed(TURRET_TRACK_SPEED_DEG_S);
        turret1.setTarget(want);
        turret2.setTarget(turret1.getTarget());   // same target, same direction: one shared gear
        boolean clipped = Math.abs(turret1.getTarget() - want) > 0.5;
        return !clipped && Math.abs(turret1.getCurrent() - turret1.getTarget()) <= ON_TARGET_DEG;
    }

    private void setDrive(double forward, double strafeRight, double turnRight, double dt) {
        double[] target = {
                forward + strafeRight + turnRight, forward - strafeRight + turnRight,
                forward - strafeRight - turnRight, forward + strafeRight - turnRight};
        double max = 1.0;
        for (double v : target) max = Math.max(max, Math.abs(v));
        double s = ACCEL_PER_S * dt;
        DcMotorEx[] m = {fl, bl, fr, br};
        for (int i = 0; i < 4; i++) {
            double v = target[i] / max;
            if (power[i] * v < 0) power[i] = 0;
            power[i] = Math.abs(v) <= Math.abs(power[i]) ? v : power[i] + Range.clip(v - power[i], -s, s);
            m[i].setPower(power[i]);
        }
    }

    protected void stopDrive() {
        for (int i = 0; i < 4; i++) power[i] = 0;
        for (DcMotorEx m : new DcMotorEx[]{fl, bl, fr, br}) if (m != null) m.setPower(0);
    }

    private void stopAll() {
        stopDrive();
        for (DcMotorEx m : new DcMotorEx[]{shooter, intake, indexer}) if (m != null) m.setPower(0);
        if (lights != null) lights.show(StatusLights.RobotState.IDLE);
    }

    private boolean driveOk() {
        return fl != null && bl != null && fr != null && br != null;
    }

    private boolean turretOk() {
        return turret1 != null && turret2 != null;
    }

    private void missing() {
        StringBuilder m = new StringBuilder();
        if (!driveOk()) m.append(" chasis");
        if (shooter == null) m.append(" shooter");
        if (intake == null || indexer == null) m.append(" intake/indexer");
        if (!turretOk()) m.append(" torreta");
        if (m.length() > 0) telemetry.addLine("FALTAN EN LA CONFIGURACION:" + m);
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
