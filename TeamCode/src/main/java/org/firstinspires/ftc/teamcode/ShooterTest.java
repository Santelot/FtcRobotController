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

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import static org.firstinspires.ftc.teamcode.RobotConfig.*;

/*
 * "Prueba de Shooter" - fill the SHOT MAP (distance -> shooter TARGET SPEED + hood angle) tile by
 * tile. The shooter holds the chosen speed by itself (ShooterController: power regulated,
 * battery-compensated), so a point recorded now still works when the battery is lower.
 *
 * CALIBRATION ROUTE (BLUE, always aiming at D4): D5 -> D6 -> C6 -> B6 -> A6.
 *   LB / RB = previous / next tile of the route, like choosing servos in "Calibracion de Servos".
 *   The map is stored by DISTANCE, so it already covers the other half and RED: the screen shows
 *   the matching tiles (same distance) for each recorded point. (RED chosen: the mirrored route
 *   C2 -> C1 -> D1 -> E1 -> F1 aiming at C3.)
 *
 * SETUP: INIT with the robot on its START SPOT (BLUE F3 / RED A4), facing into the field, alliance
 *   X = BLUE / B = RED. Position = odometry from there (HuskyLens OFF here: USE_TAGS); the turret
 *   aims by itself at the calibration target, same code as "Robot Nuevo TeleOp Campo".
 *
 *   R3 ................ DRIVE ON/OFF (starts OFF). ON: left stick = field-oriented drive,
 *                       right stick = turn, L3 = slow. Drive to the selected tile and CENTER on it.
 *   LB / RB ........... previous / next calibration tile
 *   Y / A ............. target speed +25 / -25 ticks/s (hold to repeat)
 *   D-pad up / down ... hood +1 / -1 deg (0-90, never toward the frame)
 *   D-pad <- / -> ..... turret trim 1 deg left / right
 *   RT (hold) ......... shoot: indexer backs off, shooter spins up, feeds by itself when at speed
 *                       and the turret is on target (like the TeleOp)
 *   LT (hold) ......... intake      X (hold) .. release      BACK .. stop shooter + intake
 *   B ................. RECORD this tile: tile-center distance, target speed, hood
 *
 * The recorded distance is the TILE CENTER's distance (the robot is centered on the tile); the
 * odometry tile/distance is shown next to it to confirm the robot is really there.
 * Intake + indexer always together, opposite, same power. Both turret servos always the same target.
 */
@TeleOp(name = "Prueba de Shooter", group = "Diagnostico")
public class ShooterTest extends LinearOpMode {

    // Blue route {col, row} (0-based: A=0, row 1=0); target = blue row-4 cell (D4).
    private static final int[][] BLUE_ROUTE = {{3, 4}, {3, 5}, {2, 5}, {1, 5}, {0, 5}}; // D5 D6 C6 B6 A6

    // HuskyLens OFF here (11 Dec 2026: it was doing odd things during calibration). Position = odometry
    // only, from the start spot. true = tags correct the position again, like the field TeleOp.
    public static final boolean USE_TAGS = false;

    public static final double SPEED_STEP_TPS = 25;
    public static final double START_SPEED_TPS = 1800;
    public static final double REPEAT_DELAY_S = 0.4, REPEAT_EVERY_S = 0.08; // holding Y/A
    public static final double HOOD_STEP_DEG = 1, TRIM_STEP_DEG = 1;
    public static final double ON_TARGET_DEG = 2.0;
    public static final double INTAKE_POWER = 0.40, RELEASE_POWER = 0.40, FEED_POWER = 0.75; // 12 Dec: was 1.00 (same as the TeleOp)
    public static final double MAX_DRIVE_POWER = 0.60, SLOW_DRIVE_POWER = 0.25, DRIVE_ACCEL_PER_S = 2.5;
    public static final double STICK_DEADZONE = 0.05, STRAFE_CORRECTION = 1.1;

    private DcMotorEx fl, bl, fr, br, shooter, intake, indexer;
    private DegreeServo turret1, turret2, hood;
    private ArmControl arm;
    private Odometry odometry;
    private FieldLocalizer localizer;
    private TagVision vision;
    private StatusLights lights;
    private IndexerBackoff backoff;
    private ShooterController shooterCtl;

    private TagVision.Alliance alliance = TagVision.Alliance.ANY;
    private int step = 0;
    private double speed = START_SPEED_TPS, trim = 0;
    private final ElapsedTime holdY = new ElapsedTime(), holdA = new ElapsedTime();
    private double nextRepeat = 0;
    private boolean driveOn = false, slow = false, clipped = false, feeding = false, onTarget = false;
    private final double[] wheel = new double[4];
    private final List<double[]> points = new ArrayList<>(); // {distance, speed, hood, col, row}

    private boolean lU, lD, lL, lR, lY, lA, lB, lLb, lRb, lR3, lL3;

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
        if (shooter != null) shooterCtl = new ShooterController(shooter, hardwareMap);
        intake = motor(INTAKE, INTAKE_DIR, DcMotor.ZeroPowerBehavior.FLOAT);
        indexer = motor(INDEXER, INDEXER_DIR, DcMotor.ZeroPowerBehavior.FLOAT);
        DegreeServo[] t = RobotServos.turretPair(hardwareMap);
        turret1 = t[0];
        turret2 = t[1];
        hood = RobotServos.hood(hardwareMap);
        DegreeServo[] a = RobotServos.armPair(hardwareMap);
        if (a[0] != null && a[1] != null) { arm = new ArmControl(a[0], a[1]); arm.holdZero(); }
        if (turretOk()) { turret1.holdZero(); turret2.holdZero(); }
        if (hood != null) hood.holdZero();
        if (intake != null && indexer != null) backoff = new IndexerBackoff(indexer);
        lights = new StatusLights(hardwareMap);
        if (USE_HUSKYLENS && USE_TAGS) vision = new TagVision(hardwareMap); // null = no tag corrections
        odometry = new Odometry(hardwareMap);   // zeroed on the start spot: robot STILL
        localizer = new FieldLocalizer(odometry);

        while (opModeInInit()) {
            odometry.update();
            if (gamepad1.x) alliance = TagVision.Alliance.BLUE;
            if (gamepad1.b) alliance = TagVision.Alliance.RED;
            localizer.setOrigin(FieldMap.startPose(alliance), alliance);
            lights.update(odometry.getHealth() == Odometry.Health.CALIBRATING
                    ? StatusLights.RobotState.CALIBRATING : StatusLights.RobotState.IDLE);
            telemetry.addLine("PRUEBA DE SHOOTER - robot QUIETO en su punto de inicio, viendo hacia el campo.");
            telemetry.addData("Alianza (X = AZUL, B = ROJO)", alliance == TagVision.Alliance.ANY ? "ELIGE UNA"
                    : alliance + (alliance == TagVision.Alliance.BLUE ? " - inicio F3" : " - inicio A4"));
            telemetry.addData("Ruta", routeText());
            telemetry.addData("Pinpoint", odometry.getStatusName());
            missing();
            telemetry.update();
            sleep(50);
        }
        if (isStopRequested()) { stopAll(); return; }
        if (arm != null) arm.goTo(ArmControl.Position.P1);

        ElapsedTime loop = new ElapsedTime();
        while (opModeIsActive()) {
            double dt = Math.min(loop.seconds(), 0.1);
            loop.reset();
            odometry.update();
            if (vision != null) vision.update();
            buttons();
            drive(dt);
            aim(dt);
            if (hood != null) hood.update(dt);
            shooter(dt);
            intake();
            if (arm != null) arm.update(dt);
            lights.update(chooseLights());
            show();
        }
        stopAll();
    }

    // ---------------------------------------------------------------------------------------
    private int[] tile() {
        int[] b = BLUE_ROUTE[step];
        return alliance == TagVision.Alliance.RED ? new int[]{5 - b[0], 5 - b[1]} : b; // point mirror
    }

    private double[] target() {
        return FieldMap.cell(alliance, alliance != TagVision.Alliance.RED); // blue D4, red C3
    }

    private double tileDistance() {
        int[] t = tile();
        double[] p = FieldMap.tileCenter(t[0], t[1]), g = target();
        return Math.hypot(g[0] - p[0], g[1] - p[1]);
    }

    private void buttons() {
        if (gamepad1.right_bumper && !lRb) step = Math.min(BLUE_ROUTE.length - 1, step + 1);
        if (gamepad1.left_bumper && !lLb) step = Math.max(0, step - 1);
        // Y / A: one step per press, repeating while held
        if (gamepad1.y && !lY) { speed += SPEED_STEP_TPS; holdY.reset(); nextRepeat = REPEAT_DELAY_S; }
        else if (gamepad1.y && holdY.seconds() > nextRepeat) { speed += SPEED_STEP_TPS; nextRepeat += REPEAT_EVERY_S; }
        if (gamepad1.a && !lA) { speed -= SPEED_STEP_TPS; holdA.reset(); nextRepeat = REPEAT_DELAY_S; }
        else if (gamepad1.a && holdA.seconds() > nextRepeat) { speed -= SPEED_STEP_TPS; nextRepeat += REPEAT_EVERY_S; }
        speed = Range.clip(speed, 0, 3000);
        if (gamepad1.dpad_up && !lU && hood != null) hood.nudge(HOOD_STEP_DEG);
        if (gamepad1.dpad_down && !lD && hood != null) hood.nudge(-HOOD_STEP_DEG);
        if (gamepad1.dpad_left && !lL) trim += TRIM_STEP_DEG;   // + = left
        if (gamepad1.dpad_right && !lR) trim -= TRIM_STEP_DEG;
        if (gamepad1.right_stick_button && !lR3) driveOn = !driveOn;
        if (gamepad1.left_stick_button && !lL3) slow = !slow;
        if (gamepad1.b && !lB && alliance != TagVision.Alliance.ANY) {
            int[] t = tile();
            points.add(new double[]{tileDistance(), speed, hood == null ? 0 : hood.getTarget(), t[0], t[1]});
        }
        lRb = gamepad1.right_bumper; lLb = gamepad1.left_bumper; lY = gamepad1.y; lA = gamepad1.a;
        lU = gamepad1.dpad_up; lD = gamepad1.dpad_down; lL = gamepad1.dpad_left; lR = gamepad1.dpad_right;
        lR3 = gamepad1.right_stick_button; lL3 = gamepad1.left_stick_button; lB = gamepad1.b;
    }

    /** Field-oriented mecanum, same math as "Robot Nuevo TeleOp Campo". Off = wheels stopped. */
    private void drive(double dt) {
        if (fl == null || bl == null || fr == null || br == null) return;
        double y = 0, x = 0, rx = 0;
        if (driveOn) {
            y = dz(-gamepad1.left_stick_y);
            x = dz(gamepad1.left_stick_x) * STRAFE_CORRECTION;
            rx = dz(gamepad1.right_stick_x);
            if (odometry.getHealth() == Odometry.Health.READY) {
                double h = odometry.getHeading(AngleUnit.RADIANS); // 0 = facing into the field at INIT
                double rX = x * Math.cos(h) + y * Math.sin(h);
                double rY = -x * Math.sin(h) + y * Math.cos(h);
                x = rX;
                y = rY;
            }
        }
        double d = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);
        double max = slow ? SLOW_DRIVE_POWER : MAX_DRIVE_POWER;
        double[] target = {(y + x + rx) / d * max, (y - x + rx) / d * max, (y - x - rx) / d * max, (y + x - rx) / d * max};
        DcMotorEx[] m = {fl, bl, fr, br};
        for (int i = 0; i < 4; i++) {
            double t = target[i], c = wheel[i];
            if (c * t < 0) c = 0;
            wheel[i] = Math.abs(t) <= Math.abs(c) ? t : c + Range.clip(t - c, -DRIVE_ACCEL_PER_S * dt, DRIVE_ACCEL_PER_S * dt);
            m[i].setPower(wheel[i]);
        }
    }

    /** Turret at the calibration target from the robot's real field position (odometry + tags). */
    private void aim(double dt) {
        clipped = false;
        onTarget = false;
        if (!turretOk()) return;
        localizer.update(vision, turret1.getCurrent());   // tags only correct the position
        if (localizer.known()) {
            double[] p = localizer.pose(), g = target();
            double want = FieldMap.wrapDeg(Math.toDegrees(Math.atan2(g[1] - p[1], g[0] - p[0])) - p[2] + trim);
            turret1.setSpeed(TURRET_TRACK_SPEED_DEG_S);
            turret2.setSpeed(TURRET_TRACK_SPEED_DEG_S);
            turret1.setTarget(want);
            clipped = Math.abs(turret1.getTarget() - want) > 0.5;
            onTarget = !clipped && Math.abs(turret1.getCurrent() - turret1.getTarget()) <= ON_TARGET_DEG;
        }
        turret2.setTarget(turret1.getTarget());   // same target, same direction: one shared gear
        turret1.update(dt);
        turret2.update(dt);
    }

    private boolean shootHeld() {
        return gamepad1.right_trigger > 0.35 && !gamepad1.back;
    }

    private void shooter(double dt) {
        if (shooterCtl == null) return;
        shooterCtl.update(shootHeld() ? speed : 0, dt);   // regulates the power to hold the speed
    }

    private boolean ready() {
        return shooterCtl != null && shooterCtl.isOn() && shooterCtl.ready();
    }

    private void intake() {
        feeding = false;
        if (intake == null || indexer == null) return;
        backoff.update(shootHeld());
        double p = 0;
        if (!gamepad1.back) {
            if (gamepad1.x) p = -RELEASE_POWER;
            else if (backoff.active()) p = -INDEXER_BACKOFF_POWER;
            else if (shootHeld() && backoff.done() && ready() && onTarget) { p = FEED_POWER; feeding = true; }
            else if (gamepad1.left_trigger > 0.35) p = INTAKE_POWER;
        }
        intake.setPower(p);   // same value, same moment: they are bound
        indexer.setPower(p);
    }

    private StatusLights.RobotState chooseLights() {
        if (gamepad1.back) return StatusLights.RobotState.EMERGENCY_STOP;
        if (odometry.getHealth() == Odometry.Health.CALIBRATING) return StatusLights.RobotState.CALIBRATING;
        if (clipped) return StatusLights.RobotState.TURRET_OUT_OF_RANGE;
        if (localizer.known()) {
            double[] p = localizer.pose(), g = target();
            if (FieldMap.inNoShootZone(Math.hypot(g[0] - p[0], g[1] - p[1]))) return StatusLights.RobotState.NO_SHOOT_ZONE;
        }
        if (feeding) return StatusLights.RobotState.SHOOTING;
        if (ready()) return StatusLights.RobotState.READY_TO_SHOOT;
        if (shooterCtl != null && shooterCtl.isOn()) return StatusLights.RobotState.SPINNING_UP;
        return driveOn ? StatusLights.RobotState.DRIVING : StatusLights.RobotState.IDLE;
    }

    // ---------------------------------------------------------------------------------------
    private String routeText() {
        StringBuilder sb = new StringBuilder();
        int keep = step;
        for (int i = 0; i < BLUE_ROUTE.length; i++) {
            step = i;
            int[] t = tile();
            sb.append(i == keep ? "[" : "").append(FieldMap.tileName(t[0], t[1])).append(i == keep ? "]" : "")
                    .append(i < BLUE_ROUTE.length - 1 ? " -> " : "");
        }
        step = keep;
        if (alliance != TagVision.Alliance.ANY) {
            double[] g = target();
            sb.append("  (apuntando a ").append(FieldMap.tileName(g[0], g[1])).append(")");
        }
        return sb.toString();
    }

    /** Tiles with the same distance to their target: other half of our alliance + red. */
    private static String twins(int col, int row, boolean blueRoute) {
        int bc = blueRoute ? col : 5 - col, brow = blueRoute ? row : 5 - row;  // as a blue tile
        return String.format("azul %s, %s | rojo %s, %s",
                FieldMap.tileName(bc, brow), FieldMap.tileName(bc, 5 - brow),
                FieldMap.tileName(5 - bc, 5 - brow), FieldMap.tileName(5 - bc, brow));
    }

    private void show() {
        telemetry.addLine("R3: manejar ON/OFF | LB/RB: tile | Y/A: velocidad | D-pad arr/ab: hood, izq/der: torreta");
        telemetry.addLine("RT: disparar | LT: intake | X: soltar | B: GUARDAR | BACK: parar | L3: lento");
        if (alliance == TagVision.Alliance.ANY) {
            telemetry.addLine(">> No elegiste alianza en INIT: reinicia el programa y presiona X o B.");
        } else {
            int[] t = tile();
            telemetry.addData("Ruta", routeText());
            telemetry.addData(">> PONTE EN", "TILE %s (centrado) | %d de %d | distancia al objetivo %.1f in",
                    FieldMap.tileName(t[0], t[1]), step + 1, BLUE_ROUTE.length, tileDistance());
            if (localizer.known()) {
                double[] p = localizer.pose(), g = target();
                String here = localizer.robotTileName();
                telemetry.addData("Odometria", "TILE %s %s | X %+.1f Y %+.1f in, %.0f grados | dist real %.1f in",
                        here, here.equals(FieldMap.tileName(t[0], t[1])) ? "OK" : "<- NO ES EL TILE ELEGIDO",
                        p[0], p[1], p[2], Math.hypot(g[0] - p[0], g[1] - p[1]));
            } else {
                telemetry.addData("Odometria", "sin posicion (Pinpoint: %s)", odometry.getStatusName());
            }
            telemetry.addData("Torreta", "%s | ajuste %+.0f grados%s", turretOk() ? String.format("%+.1f grados", turret1.getTarget()) : "falta",
                    trim, clipped ? " | FUERA DE ALCANCE: gira el robot" : onTarget ? " | en el objetivo" : "");
            telemetry.addData("Tags -> posicion", vision == null ? "HuskyLens APAGADA en esta prueba (solo odometria)" : localizer.status());
        }
        telemetry.addData("Manejo (R3)", driveOn ? (slow ? "ON lento" : "ON") : "OFF");
        telemetry.addData("Velocidad objetivo (Y/A)", "%.0f ticks/s (~%.0f rpm de motor)", speed, ShooterController.rpm(speed));
        telemetry.addData("Shooter", "%s | %s", shooterCtl == null ? "no configurado" : shooterCtl.describe(),
                feeding ? "ALIMENTANDO" : ready() ? (onTarget ? "LISTO" : "listo, esperando torreta")
                : shooterCtl != null && shooterCtl.isOn() ? "acelerando" : "apagado");
        telemetry.addData("Hood", hood == null ? "no configurado" : String.format("%.0f grados", hood.getTarget()));
        if (backoff != null && backoff.active()) telemetry.addData("Indexer", "retrocediendo");

        List<double[]> sorted = new ArrayList<>(points);
        Collections.sort(sorted, (x, y) -> Double.compare(x[0], y[0]));
        telemetry.addData("Puntos guardados (B)", sorted.size());
        for (double[] q : sorted) {
            telemetry.addLine(String.format("  %s  %.1f in  vel %.0f  hood %.0f  = %s", FieldMap.tileName((int) q[3], (int) q[4]),
                    q[0], q[1], q[2], twins((int) q[3], (int) q[4], alliance != TagVision.Alliance.RED)));
        }
        if (!sorted.isEmpty()) {
            StringBuilder d = new StringBuilder(), pw = new StringBuilder(), h = new StringBuilder();
            for (int i = 0; i < sorted.size(); i++) {
                String sep = i == 0 ? "" : ", ";
                d.append(sep).append(String.format("%.1f", sorted.get(i)[0]));
                pw.append(sep).append(String.format("%.0f", sorted.get(i)[1]));
                h.append(sep).append(String.format("%.0f", sorted.get(i)[2]));
            }
            telemetry.addLine("Copiar a FieldTeleOp (sirve para las dos mitades y para ROJO):");
            telemetry.addLine("SHOT_DIST_IN = {" + d + "};");
            telemetry.addLine("SHOT_SPEED_TPS = {" + pw + "};");
            telemetry.addLine("SHOT_HOOD_DEG = {" + h + "};");
        }
        missing();
        telemetry.update();
    }

    private boolean turretOk() {
        return turret1 != null && turret2 != null;
    }

    private void missing() {
        StringBuilder m = new StringBuilder();
        if (fl == null || bl == null || fr == null || br == null) m.append(" chasis");
        if (shooter == null) m.append(" shooter");
        if (intake == null || indexer == null) m.append(" intake/indexer");
        if (!turretOk()) m.append(" torreta");
        if (hood == null) m.append(" hood");
        if (m.length() > 0) telemetry.addLine("FALTAN EN LA CONFIGURACION:" + m);
    }

    private static double dz(double v) {
        return Math.abs(v) < STICK_DEADZONE ? 0 : v;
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

    private void stopAll() {
        for (DcMotorEx m : new DcMotorEx[]{fl, bl, fr, br, shooter, intake, indexer}) if (m != null) m.setPower(0);
        if (lights != null) lights.show(StatusLights.RobotState.IDLE);
    }
}
