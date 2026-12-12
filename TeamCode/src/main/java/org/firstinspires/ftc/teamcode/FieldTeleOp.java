package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.ArrayList;
import java.util.List;

import static org.firstinspires.ftc.teamcode.RobotConfig.*;

/*
 * TWO DRIVERS (11 Dec 2026):
 *   DRIVER 1 (gamepad1): drive (left stick), turn (right stick), L3 slow, A = "forward" re-zero,
 *                        B (hold 0.5 s) = CORNER RESET: robot squared in the BLUE F6 / RED A1 corner,
 *                        back to our alliance wall, side to the end wall -> position + heading reset.
 *   DRIVER 2 (gamepad2): everything else (RT shoot, LT/B intake, X release, Y turret follow,
 *                        D-pad ramp + manual turret, R3 turret center, RB/LB hood, right stick trim,
 *                        BACK stop shooter + intake).
 *   Hold START + BACK for 5 s on EITHER controller -> ALL controls on that controller (testing with
 *   one controller); do it again on that controller -> back to two drivers.
 * HuskyLens OFF (RobotConfig.USE_HUSKYLENS): pure odometry, corrected with the B corner reset.
 *
 * "Final Biobuzz Dec11" (was "Robot Nuevo TeleOp Campo") - like "Robot Nuevo TeleOp" (same tuning), but the robot drives
 * FIELD-ORIENTED: pushing the left stick forward always moves the robot AWAY FROM THE DRIVERS,
 * whichever way the robot is facing. Heading comes from the goBILDA Pinpoint. The turret FOLLOWS
 * the hive on its own (HuskyLens, or odometry when no tag is in view).
 *
 *   Drive (field-oriented) ............. Left stick
 *   Turn ............................... Right stick (left/right)
 *   Shoot (auto-feed at speed) ......... RT  (RT only; A is no longer fire)
 *   Re-zero "forward" (press) .......... A   - press while the robot faces AWAY from the drivers
 *   Turret auto-follow ON/OFF (press) .. Y   - ON at PLAY
 *   Turret manual (only when follow OFF) D-pad left/right, R3 center
 *   Ramp (press) ....................... D-pad down = one step down (P1 -> P2), up = back to P1
 *   Everything else .................... as in "Robot Nuevo TeleOp"
 *     LT/B intake | X release | RB/LB hood | L3 slow | BACK stop shooter+intake
 *
 * TURRET FOLLOW (Y): the turret points at OUR hive's UP cell from the robot's FIELD POSITION.
 *   Position = odometry (Pinpoint) corrected by AprilTags (FieldLocalizer): every tag the
 *   HuskyLens sees gives an absolute position (distance from its size, direction from where it is
 *   in the picture), and the tag wins over the odometry. Tags are NOT used to center the turret.
 *   Seeing a tag also tells which cell of that hive is up (the camera can't see a down cell).
 *   No field position (no alliance) -> the turret holds still.
 *   Alliance: X = BLUE, B = RED in INIT (comes from the autonomous when it ran).
 * SHOOTER SPEED + HOOD: the shooter holds a TARGET SPEED (ShooterController: power regulated
 *   automatically, battery-compensated). Speed and hood come from the distance to the aim point
 *   (SHOT_DIST_IN -> SHOT_SPEED_TPS and SHOT_HOOD_DEG, filled with "Prueba de Shooter"); else
 *   SHOOTER_SPEED_TPS and manual hood. While the
 *   turret is following, RB/LB TRIM the hood around the map value instead of moving it freely.
 * NO-SHOOT RADIUS: closer than FieldMap.MIN_SHOT_DISTANCE_IN (1.5 tiles) to the aim target ->
 *   shooter OFF (RT ignored) and the LEDs flow yellow/purple, so the drivers back away first.
 * TURRET CORRECTION: SHOT_TURRET_TRIM_DEG (measured) is added to the aim, by distance, with the
 *   sign mirrored by side (FieldMap.turretTrimSign).
 *   SHOT_TUNING: while RT is held, right stick UP/DOWN trims the power (shown on screen).
 * SHOOT (RT pressed): intake + indexer first turn OUTWARD a little (IndexerBackoff, like X), so no
 *   pollen touches the shooter while it spins up; then feed when at speed and on target.
 * FIELD POSITION: after "Auto: Estacionar" the TeleOp keeps the Pinpoint's count (hand-off, see
 *   FieldMap). Without an autonomous: put the robot on the start spot, choose the alliance in INIT.
 *   BACK in INIT = ignore the autonomous's position (resets the Pinpoint: robot STILL).
 *   RB in INIT (robot on the start spot, a tag in view) = calibrate the tag distance (K).
 * RAMP: ZERO in INIT, goes to P1 at PLAY. The D-pad never takes it back to ZERO.
 *
 * If the Pinpoint is missing or faulty, driving falls back to ROBOT-oriented (screen says so).
 * INIT: every servo goes to its ZERO (the calibrated start pose) as soon as INIT is pressed.
 * SAFETY LOCK: after PLAY the wheels stay off until all sticks read centered (STICK_CENTERED).
 */
public abstract class FieldTeleOp extends LinearOpMode {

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
    // FEED: while RT is held AND the shooter is at speed, intake + indexer go to this power to
    // push the stored pollen into the shooter with punch. The rest of the time they stay at
    // INTAKE_POWER, so pollen is stored instead of being sent straight to the shooter.
    public static final double FEED_POWER = 0.75;   // 12 Dec: was 1.00

    // ---------------- Shooter ----------------
    // Target speed (encoder ticks/s) when the field position is unknown. PRELIMINARY.
    public static final double SHOOTER_SPEED_TPS = 1800;

    // ---------------- Turret follow ----------------
    public static final boolean FOLLOW_AT_START = true;   // turret follow is ON at PLAY (Y toggles)
    public static final boolean FEED_ONLY_WHEN_ALIGNED = true; // feed only once the turret is on target
    public static final double ON_TARGET_DEG = 2.0;       // turret command within this of the aim = on target

    // >>>>>>>>>>>>  SHOT TABLE BY DISTANCE - PRELIMINARY, FILL FROM TESTS  <<<<<<<<<<<<
    // Robot center -> aim point distance in inches (increasing) -> shooter TARGET SPEED + hood.
    // Between points the values are interpolated; outside, the end value is used.
    // How to fill it: from several spots, hold RT, trim with the right stick until shots score,
    // read "al objetivo ... in" and "pot" on the Driver Hub, write them here.
    public static final boolean AUTO_SHOOTER_POWER = true;
    // CALIBRATED 11 Dec 2026 with "Prueba de Shooter" (blue, aiming at D4): D6, C6, B6, A6.
    public static final double[] SHOT_DIST_IN = {45.5, 51.7, 66.2, 84.8};
    // Shooter TARGET SPEED (ticks/s) for each SHOT_DIST_IN point.
    public static final double[] SHOT_SPEED_TPS = {1150, 1150, 1125, 1300}; // comp pollen, tuned per tile 11 Dec
    // Hood angle (deg up from ZERO) for each SHOT_DIST_IN point.
    public static final double[] SHOT_HOOD_DEG = {0, 0, 11, 11};
    // Turret correction (deg, + = left) for each point, measured WEST of the target in the blue
    // upper half; mirrored elsewhere by FieldMap.turretTrimSign(). Set all 0 to switch it off.
    public static final double[] SHOT_TURRET_TRIM_DEG = {0, 13, 29, 34};
    public static final boolean AUTO_HOOD = true;          // hood from the map while the turret follows
    public static final boolean SUPPRESS_SHOOTER_IN_NO_SHOOT_ZONE = false; // 12 Dec: LED warning only - a drifting position cut the flywheel
    public static final boolean SHOT_TUNING = false;      // 12 Dec: OFF - an accidental stick push left the speed low all match
    public static final double SPEED_TRIM_RATE_TPS = 300; // trim change per second at full stick
    public static final double SPEED_TRIM_MAX_TPS = 600;
    // "At speed" / the regulation itself: ShooterController + SHOOTER_* in RobotConfig.

    // ---------------- Hardware ----------------
    private DcMotorEx frontLeft, backLeft, frontRight, backRight, shooter, intake, indexer;
    private DegreeServo arm1, arm2, turret1, turret2, hood;
    private ArmControl arm;      // null unless both ramp servos exist
    private FieldLocalizer localizer;
    private IndexerBackoff backoff; // null unless intake + indexer exist
    private StatusLights lights;
    private Odometry odometry;   // always on here: field-oriented driving needs the heading
    private TagVision vision;    // null while USE_HUSKYLENS is false

    private boolean driveOk, armOk, turretOk, hoodOk, intakeOk, shooterOk;
    private final List<String> missing = new ArrayList<>();

    // ---------------- State ----------------
    private final double[] wheelPower = new double[4];   // FL, BL, FR, BR (after the ramp)
    private double intakePower = 0;  // shared by intake AND indexer
    private boolean shooterOn = false;
    private ShooterController shooterCtl;          // holds the flywheel at the target speed
    private double shooterTarget = SHOOTER_SPEED_TPS; // target speed (ticks/s) right now
    private double shotTrim = 0;                  // SHOT_TUNING offset (ticks/s)
    private boolean aiming = false;               // turret is following the field position
    private boolean followOn = FOLLOW_AT_START && ODOMETRY_FOR_AIMING; // 12 Dec: no aiming from odometry -> manual turret
    private String aimSource = "";
    private boolean turretClipped = false;
    private double headingZeroRad = 0;            // A: "forward" for field driving

    /** BLUE or RED: fixed by the program ("Final Biobuzz Dec11 BLUE" / "... RED"). */
    protected abstract TagVision.Alliance programAlliance();

    /** Pinpoint heading at which the robot faces AWAY from our drivers (our alliance wall). */
    private double awayHeadingRad() {
        if (origin == null) return 0;
        double away = alliance == TagVision.Alliance.RED ? 0 : 180;   // field heading, CCW +
        return Math.toRadians(FieldMap.wrapDeg(away - origin[2]));
    }
    private boolean handoff = false;              // field position came from the autonomous
    private boolean handoffMismatch = false;      // there was one, but from the other alliance
    private TagVision.Alliance alliance = TagVision.Alliance.ANY;
    private double[] origin = null;               // where the Pinpoint's zero is on the field
    private double aimDistance = -1;
    private boolean lastRB = false;
    private double hoodTrim = 0;                  // RB/LB while the hood follows the map
    private boolean feeding = false;
    private double lastLoopMs = 0;
    private boolean slowMode = false, fieldMode = false;
    private boolean driveArmed = false; // see STICK_CENTERED
    private boolean lastY = false, lastA = false, lastL3 = false, lastDUp = false, lastDDown = false;

    // ---------------- Controls (DSIM layout) - every button is read ONLY here ----------------
    private static final double TRIGGER_PRESSED = 0.35; // DSIM's trigger threshold
    // DRIVER 1 = drv(), DRIVER 2 = ops(); in single-controller mode both are the same controller.
    // 12 Dec (plan B): RB / LB also SHOOT, at a FIXED speed (turret aim + correction as usual, map speed ignored)
    public static final double FIXED_RB_TPS = 1300;
    public static final double FIXED_LB_TPS = 1175;
    private boolean shootHeld()    { return ops().right_trigger > TRIGGER_PRESSED || ops().right_bumper || ops().left_bumper; }
    private boolean intakeHeld()   { return ops().left_trigger > TRIGGER_PRESSED; }
    private boolean releaseHeld()  { return ops().x && !ops().start; }
    private boolean cornerButton() { return singlePad == 0 && ops().b && !ops().start; } // driver 2 B (one controller: B = corner reset)

    // ---- 12 Dec: FIXED CORNER mode (driver 2 B). Odometry ignored for aiming: the robot is assumed to
    // be on the CENTER of BLUE F6 / RED A1 (1st press) or BLUE F1 / RED A6 (2nd press, then alternates),
    // drivetrain facing the field center. Turret angle, hood and speed = map values for that spot.
    // Y leaves it (back to automatic aiming).
    private int cornerMode = 0;          // 0 off, 1 = F6 / A1, 2 = F1 / A6
    private boolean lastX = false;
    private double cornerDist = 0;

    // ---- FIXED CORNER VALUES (12 Dec). Corner 1 = BLUE F6 / RED A1, corner 2 = BLUE F1 / RED A6 (red is the
    // blue corner turned 180 deg, so the SAME numbers). Turret: REAL degrees from straight ahead,
    // + = LEFT (counter-clockwise from above), - = RIGHT (converted with RobotConfig.TURRET_REAL_PER_CMD).
    // Geometry (12 Dec, 2nd version): robot on the tile CENTER, front ALONG our alliance wall toward the
    // middle of the wall (BLUE F6 faces F5, F1 faces F2; RED A1 faces A2, A6 faces A5).
    //   F6: D4 center at -135 deg, robot heading -90 -> turret 45 deg RIGHT (-45)
    //   F1: middle of the angle to D4's two upper corners = 119.4 deg, robot heading +90 -> 29.4 deg LEFT
    //   D6 (3rd press; red C1): turret straight ahead (0)
    // Speed / hood = shot map at the distance to the D4 cell: F6 64.8 in -> 1127 / 9.9; F1 85.8 in -> 1300 / 11;
    // D6 45.5 in -> 1150 / 0.
    // TUNING LIVE (two drivers, corner mode ON, driver 2): D-pad <- / -> turret 1 deg per press,
    // right stick up/down speed, left stick up/down hood. The Driver Hub shows the final numbers:
    // copy them here.
    public static final double CORNER1_TURRET_DEG = -45.0, CORNER1_SPEED_TPS = 1127, CORNER1_HOOD_DEG = 9.9;
    public static final double CORNER2_TURRET_DEG = +45.0, CORNER2_SPEED_TPS = 1300, CORNER2_HOOD_DEG = 11.0;
    public static final double CORNER3_TURRET_DEG = 0.0,   CORNER3_SPEED_TPS = 1150, CORNER3_HOOD_DEG = 0.0;
    public static final double CORNER_TRIM_SPEED_TPS_S = 100;  // right stick full = 100 ticks/s per second
    public static final double CORNER_TRIM_HOOD_DEG_S = 5;     // left stick full = 5 deg per second
    private final double[] cTurretTrim = new double[4], cSpeedTrim = new double[4], cHoodTrim = new double[4];
    private boolean lastCornerL = false, lastCornerR = false;

    private double cornerTurretDeg() { return (cornerMode == 1 ? CORNER1_TURRET_DEG : cornerMode == 2 ? CORNER2_TURRET_DEG : CORNER3_TURRET_DEG) + cTurretTrim[cornerMode]; }
    private double cornerSpeedTps()  { return (cornerMode == 1 ? CORNER1_SPEED_TPS : cornerMode == 2 ? CORNER2_SPEED_TPS : CORNER3_SPEED_TPS) + cSpeedTrim[cornerMode]; }
    private double cornerHoodDeg()   { return (cornerMode == 1 ? CORNER1_HOOD_DEG : cornerMode == 2 ? CORNER2_HOOD_DEG : CORNER3_HOOD_DEG) + cHoodTrim[cornerMode]; }

    /** Live tuning of the corner values (two-driver mode only: in one-controller mode the sticks drive). */
    private void tuneCorner(double dt) {
        if (cornerMode == 0 || singlePad != 0) return;
        boolean l = ops().dpad_left, r = ops().dpad_right;
        if (l && !lastCornerL) cTurretTrim[cornerMode] = Math.min(cTurretTrim[cornerMode] + 1, 20);   // 1 deg LEFT (max 20)
        if (r && !lastCornerR) cTurretTrim[cornerMode] = Math.max(cTurretTrim[cornerMode] - 1, -20);  // 1 deg RIGHT
        lastCornerL = l;
        lastCornerR = r;
        double rs = -ops().right_stick_y, ls = -ops().left_stick_y;
        if (Math.abs(rs) > 0.3) cSpeedTrim[cornerMode] += rs * CORNER_TRIM_SPEED_TPS_S * dt;
        if (Math.abs(ls) > 0.3) cHoodTrim[cornerMode] += ls * CORNER_TRIM_HOOD_DEG_S * dt;
    }
    public static final double FIXED_RB_HOOD_DEG = 11;   // RB/LB in MANUAL turret: hood of the map point
    public static final double FIXED_LB_HOOD_DEG = 0;    // with that speed (1300 -> 11 deg, 1175 -> 0 deg)

    /** Virtual pose {x, y, heading} for the fixed corner mode. */
    private double[] cornerVirtualPose() {
        boolean red = alliance == TagVision.Alliance.RED;
        double[] c = cornerMode == 1 ? (red ? FieldMap.tileCenter(0, 0) : FieldMap.tileCenter(5, 5))
                   : cornerMode == 2 ? (red ? FieldMap.tileCenter(0, 5) : FieldMap.tileCenter(5, 0))
                   : (red ? FieldMap.tileCenter(2, 0) : FieldMap.tileCenter(3, 5));
        return new double[]{c[0], c[1], c[1] > 0 ? -90 : 90};   // front along the wall, toward the middle
    }

    private String cornerName() {
        boolean red = alliance == TagVision.Alliance.RED;
        return cornerMode == 1 ? (red ? "A1" : "F6") : cornerMode == 2 ? (red ? "A6" : "F1") : (red ? "C1" : "D6");
    }

    /** Distance used by the map: the fixed corner's, or the odometry's. */
    private double shotDistance() {
        return cornerMode != 0 ? cornerDist : localizer.distanceToAim();
    }
    private boolean rampDownHeld() { return ops().dpad_down; }
    private boolean rampUpHeld()   { return ops().dpad_up; }
    private boolean turretLeftHeld()  { return ops().dpad_left; }
    private boolean turretRightHeld() { return ops().dpad_right; }
    private boolean turretCenterHeld() { return ops().right_stick_button; }
    private boolean hoodUpHeld()   { return false; } // RB / LB are now fixed-speed shooting
    private boolean hoodDownHeld() { return false; }
    private boolean resetHeadingButton() { return drv().a && !drv().start; } // START + A = assign controller
    private boolean cornerResetButton()  { return drv().b; }
    private boolean followToggleButton() { return ops().y; }
    private boolean slowModeButton()  { return drv().left_stick_button; }
    private boolean stopAllHeld()  { return ops().back && !ops().start; } // not while switching modes

    // ---------------- Controller mode ----------------
    public static final double SINGLE_PAD_HOLD_S = 5.0;   // START + BACK held this long
    public static final double CORNER_RESET_HOLD_S = 0.5; // B held this long
    private int singlePad = 0;                            // 0 = two drivers, 1 / 2 = all on that controller
    private final ElapsedTime comboTimer1 = new ElapsedTime(), comboTimer2 = new ElapsedTime();
    private boolean combo1 = false, combo2 = false, comboDone1 = false, comboDone2 = false;
    private final ElapsedTime cornerTimer = new ElapsedTime();
    private boolean cornerHeld = false, cornerDone = false;
    private String lastCornerReset = "";

    private Gamepad drv() { return singlePad == 2 ? gamepad2 : gamepad1; }
    private Gamepad ops() { return singlePad == 1 ? gamepad1 : gamepad2; }

    /** START + BACK held 5 s on a controller: everything on it (again: back to two drivers). */
    private void updateControllerMode() {
        boolean h1 = gamepad1.start && gamepad1.back, h2 = gamepad2.start && gamepad2.back;
        if (h1 && !combo1) { comboTimer1.reset(); comboDone1 = false; }
        if (h2 && !combo2) { comboTimer2.reset(); comboDone2 = false; }
        combo1 = h1;
        combo2 = h2;
        if (h1 && !comboDone1 && comboTimer1.seconds() >= SINGLE_PAD_HOLD_S) { singlePad = singlePad == 1 ? 0 : 1; comboDone1 = true; }
        if (h2 && !comboDone2 && comboTimer2.seconds() >= SINGLE_PAD_HOLD_S) { singlePad = singlePad == 2 ? 0 : 2; comboDone2 = true; }
    }

    private String controllerModeLine() {
        String mode = singlePad == 0 ? "DOS PILOTOS (control 1: manejo + A/B | control 2: lo demas)"
                : "UN SOLO CONTROL: todo en el control " + singlePad;
        double t = Math.max(combo1 && !comboDone1 ? comboTimer1.seconds() : 0, combo2 && !comboDone2 ? comboTimer2.seconds() : 0);
        return t > 0 ? mode + String.format(" | cambiando en %.1f s", SINGLE_PAD_HOLD_S - t) : mode;
    }

    /** Driver 1 holds B: robot squared in our corner -> position + heading reset (odometry only). */
    private void updateCornerReset() {
        boolean b = cornerResetButton() && !drv().start;
        if (b && !cornerHeld) { cornerTimer.reset(); cornerDone = false; }
        cornerHeld = b;
        if (!b || cornerDone || cornerTimer.seconds() < CORNER_RESET_HOLD_S) return;
        cornerDone = true;
        // Nearest corner on OUR alliance wall: BLUE F6 (rear) / F1 (audience), RED A1 / A6.
        boolean audienceHalf = localizer.known() ? localizer.pose()[1] < 0 : alliance == TagVision.Alliance.RED;
        double[] c = FieldMap.cornerPose(alliance, audienceHalf);
        if (c == null || odometry == null) { lastCornerReset = "NO: elige alianza en INIT"; return; }
        odometry.setPose(0, 0, 0);          // the Pinpoint's zero = here, facing into the field
        origin = c;
        localizer.setOrigin(origin, alliance);
        headingZeroRad = awayHeadingRad();  // field driving: forward = away from the drivers again (0 here)
        handoff = false;
        lastCornerReset = "OK en " + FieldMap.tileName(c[0], c[1]);
    }

    @Override
    public void runOpMode() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        initHardware();

        // INIT: every servo to its ZERO (calibrated start pose). Only complete pairs.
        if (armOk) arm.holdZero();
        if (turretOk) { turret1.holdZero(); turret2.holdZero(); }
        if (hoodOk) hood.holdZero();

        while (opModeInInit()) {
            if (odometry != null) odometry.update();
            if (handoff && (gamepad1.back || gamepad2.back)) { // ignore the autonomous's position
                handoff = false;
                odometry.resetAndCalibrate();         // robot must be STILL
            }
            if (!handoff) {
                origin = FieldMap.startPose(alliance);
            }
            localizer.setOrigin(origin, alliance);
            if (vision != null) {
                vision.setAlliance(alliance);
                vision.update();
                double k = localizer.measureK(vision, 0);
                if (!Double.isNaN(k)) {
                    if (gamepad1.right_bumper && !lastRB) localizer.setK(k);
                    telemetry.addData("Calibrar distancia (RB)", String.format(
                            "%s ancho %d px -> K medida %.0f | en uso %.0f (copiar a TAG_DISTANCE_K)",
                            TagVision.describe(vision.getLocTagId()), vision.getLocWidthPx(), k, localizer.getK()));
                }
                lastRB = gamepad1.right_bumper;
            }
            telemetry.addData("ALIANZA", ">>> %s <<< (la decide el programa)%s",
                    alliance == TagVision.Alliance.RED ? "ROJA" : "AZUL", handoffMismatch ? "  OJO: el autonomo era de la OTRA alianza, se ignoro" : "");
            telemetry.addData("Posicion en el campo", handoff
                    ? "DEL AUTONOMO (BACK = ignorarla y usar el punto de inicio)"
                    : origin == null ? "desconocida: elige alianza"
                    : "robot en el PUNTO DE INICIO: " + (alliance == TagVision.Alliance.RED ? "tile A4" : "tile F3")
                    + ", centrado, espalda a la pared");
            lights.update(odometry != null && odometry.getHealth() == Odometry.Health.CALIBRATING
                    ? StatusLights.RobotState.CALIBRATING
                    : alliance == TagVision.Alliance.RED ? StatusLights.RobotState.ALLIANCE_RED : StatusLights.RobotState.ALLIANCE_BLUE);
            telemetry.addLine("ROBOT NUEVO TELEOP - servos en su CERO. Robot quieto mientras esta en INIT.");
            showControls();
            telemetry.addLine("Robot viendo HACIA AFUERA de los drivers: esa sera la direccion 'adelante'.");
            showPose();
            telemetry.addData("Control", controllerLine());
            telemetry.addLine("Piloto 2: asigna su control con START + B.");
            if (!sticksCentered()) telemetry.addLine(">> OJO: un stick NO esta en el centro. El manejo se queda bloqueado hasta que lo este.");
            showMissing();
            telemetry.update();
            sleep(50);
        }
        if (isStopRequested()) {
            stopEverything();
            return;
        }

        FieldMap.consumeHandoff();                    // used once
        headingZeroRad = awayHeadingRad();            // "forward" = away from our drivers, whatever the auto's start heading
        if (armOk) arm.goTo(ArmControl.Position.P1);  // resting position during the match

        ElapsedTime loopTimer = new ElapsedTime();
        while (opModeIsActive()) {
            lastLoopMs = loopTimer.seconds() * 1000;
            double dt = Math.min(loopTimer.seconds(), 0.1); // cap: a slow loop never makes a big jump
            loopTimer.reset();

            updateControllerMode();   // START + BACK 5 s: one controller / two drivers
            updateCornerReset();      // driver 1 holds B in our corner
            boolean stopAll = stopAllHeld();

            if (vision != null) vision.update(); // fresh picture before the turret uses it
            drive(dt);
            updateArm(dt);
            updateTurret(dt);
            updateHood(dt);
            updateShooter(dt, stopAll);
            updateIntake(dt, stopAll);
            updateSensors();

            lights.update(chooseLights(stopAll)); // sent to the Prism only when the state changes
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
        if (shooter != null) shooterCtl = new ShooterController(shooter, hardwareMap);
        // 12 Dec: BRAKE - when feeding stops (wheel below speed) they stop at once instead of coasting
        // pollen into a slow flywheel.
        intake = motor(INTAKE, INTAKE_DIR, DcMotor.ZeroPowerBehavior.BRAKE);
        indexer = motor(INDEXER, INDEXER_DIR, DcMotor.ZeroPowerBehavior.BRAKE);

        DegreeServo[] arm = RobotServos.armPair(hardwareMap);
        DegreeServo[] turret = RobotServos.turretPair(hardwareMap);
        arm1 = found(arm[0], ARM_SERVO_1);
        arm2 = found(arm[1], ARM_SERVO_2);
        turret1 = found(turret[0], TURRET_SERVO_1);
        turret2 = found(turret[1], TURRET_SERVO_2);
        hood = found(RobotServos.hood(hardwareMap), HOOD_SERVO);

        driveOk = frontLeft != null && backLeft != null && frontRight != null && backRight != null;
        armOk = arm1 != null && arm2 != null;
        if (armOk) this.arm = new ArmControl(arm1, arm2);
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
        // After the autonomous: keep the Pinpoint's count (no reset). Otherwise zero + calibrate.
        alliance = programAlliance();
        handoff = FieldMap.handoffAvailable() && FieldMap.handoffAlliance() == alliance;
        handoffMismatch = FieldMap.handoffAvailable() && !handoff;
        if (handoff) origin = FieldMap.handoffOrigin();
        else origin = FieldMap.startPose(alliance);
        odometry = new Odometry(hardwareMap, !handoff); // reset: robot must be still
        localizer = new FieldLocalizer(odometry);
        if (intakeOk) backoff = new IndexerBackoff(indexer);
        if (USE_ODOMETRY && !odometry.isConnected()) missing.add("pinpoint (manejo cae a orientado al ROBOT)");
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
        odometry.update(); // fresh pose for this loop (also feeds the telemetry)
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

        if (resetHeadingButton() && !lastA && odometryReady()) {
            // "Forward" = where the robot faces right now. The Pinpoint is NOT touched, so the
            // field position used by the turret stays correct.
            headingZeroRad = odometry.getHeading(AngleUnit.RADIANS);
        }
        lastA = resetHeadingButton();
        if (slowModeButton() && !lastL3) slowMode = !slowMode;
        lastL3 = slowModeButton();

        double y = deadzone(-drv().left_stick_y);                    // forward +
        double x = deadzone(drv().left_stick_x) * STRAFE_CORRECTION; // right +
        double rx = deadzone(drv().right_stick_x);                   // turn right +
        fieldMode = odometryReady();
        if (fieldMode) {
            // Stick is in FIELD terms (up = away from drivers). Rotate it into ROBOT terms.
            // Pinpoint heading: CCW positive, 0 = the robot's facing when zeroed.
            double h = odometry.getHeading(AngleUnit.RADIANS) - headingZeroRad;
            double robotX = x * Math.cos(h) + y * Math.sin(h);   // right
            double robotY = -x * Math.sin(h) + y * Math.cos(h);  // forward
            x = robotX;
            y = robotY;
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
        if (followToggleButton() && !lastY) {
            if (cornerMode != 0) { cornerMode = 0; followOn = ODOMETRY_FOR_AIMING; }   // Y leaves the corner mode
            else followOn = !followOn;
        }
        lastY = followToggleButton();
        if (cornerButton() && !lastX) cornerMode = cornerMode == 1 ? 2 : cornerMode == 2 ? 3 : 1;   // F6 -> F1 -> D6 -> F6
        lastX = cornerButton();
        if (!turretOk) return;

        // position first: odometry corrected by any tag in this picture
        localizer.update(vision, turret1.getCurrent());

        turretClipped = false;
        aiming = false;
        if (cornerMode != 0) {
            double[] v = cornerVirtualPose();
            double[] t = FieldMap.cell(alliance, alliance != TagVision.Alliance.RED); // both corners: BLUE D4 / RED C3
            cornerDist = Math.hypot(t[0] - v[0], t[1] - v[1]);
            tuneCorner(dt);
            double want = cornerTurretDeg() / TURRET_REAL_PER_CMD;   // real deg -> command (see CORNER1/2_TURRET_DEG)
            aimSource = String.format("ESQUINA FIJA %s -> %s (%.0f in)", cornerName(), FieldMap.tileName(t[0], t[1]), cornerDist);
            aiming = true;
            setTurretSpeed(TURRET_TRACK_SPEED_DEG_S);
            turret1.setTarget(want);
            turretClipped = Math.abs(turret1.getTarget() - want) > 0.5;
        } else if (!followOn) {
            aimSource = "MANUAL";
            setTurretSpeed(TURRET_SPEED_DEG_S);
            double step = TURRET_SPEED_DEG_S * dt;
            if (turretLeftHeld()) turret1.nudge(step);    // left = positive
            if (turretRightHeld()) turret1.nudge(-step);
            if (turretCenterHeld()) turret1.setTarget(0); // glides back at the set speed
        } else if (localizer.known()) {
            aimSource = "objetivo " + localizer.aimTileName();
            aiming = true;
            setTurretSpeed(TURRET_TRACK_SPEED_DEG_S);
            double want = localizer.turretAngleToAim() + turretTrimFromMap();
            turret1.setTarget(want); // DegreeServo clips to the limits
            turretClipped = Math.abs(turret1.getTarget() - want) > 0.5; // hive beyond a cable limit
        } else {
            aimSource = "sin posicion (elige alianza)"; // hold where it is
        }
        turret2.setTarget(turret1.getTarget()); // same target, same direction: they share one gear
        turret1.update(dt);
        turret2.update(dt);
    }

    /** Both turret servos always get the same speed. */
    private void setTurretSpeed(double degPerS) {
        turret1.setSpeed(degPerS);
        turret2.setSpeed(degPerS);
    }

    private void updateHood(double dt) {
        if (!hoodOk) return;
        double step = HOOD_SPEED_DEG_S * dt;
        if (hoodFromMap()) {
            if (hoodUpHeld()) hoodTrim += step;  // trim around the map value
            if (hoodDownHeld()) hoodTrim -= step;
            hoodTrim = Range.clip(hoodTrim, -HOOD_MAX_DEG, HOOD_MAX_DEG);
            hood.setTarget(cornerMode != 0 ? cornerHoodDeg()
                    : table(SHOT_DIST_IN, SHOT_HOOD_DEG, shotDistance()) + hoodTrim); // clipped 0..90
        } else if (ops().right_bumper || ops().left_bumper) {   // fixed speed in MANUAL: matching hood
            hood.setTarget(ops().right_bumper ? FIXED_RB_HOOD_DEG : FIXED_LB_HOOD_DEG);
        } else {
            if (hoodUpHeld()) hood.nudge(step);    // up, max HOOD_MAX_DEG (90 = 1/4 turn)
            if (hoodDownHeld()) hood.nudge(-step); // never below 0 = never past ZERO toward the frame
        }
        hood.update(dt);
    }

    private boolean hoodFromMap() {
        return AUTO_HOOD && aiming && (cornerMode != 0 || localizer.known()) && SHOT_HOOD_DEG.length == SHOT_DIST_IN.length;
    }

    /** Too close to the aim target to shoot (position known). */
    private boolean inNoShootZone() {
        return cornerMode == 0 && localizer != null && localizer.known() && FieldMap.inNoShootZone(localizer.distanceToAim());
    }

    /** Measured turret correction for this distance, sign mirrored by side of the target. */
    private double turretTrimFromMap() {
        if (SHOT_TURRET_TRIM_DEG.length != SHOT_DIST_IN.length) return 0;
        double[] p = localizer.pose(), t = localizer.aimPoint();
        return FieldMap.turretTrimSign(p[0], t[0], t[1]) * table(SHOT_DIST_IN, SHOT_TURRET_TRIM_DEG, localizer.distanceToAim());
    }

    private boolean shooterSuppressed() {
        return SUPPRESS_SHOOTER_IN_NO_SHOOT_ZONE && inNoShootZone();
    }

    // =====================================================================================
    // Intake + indexer (mechanically bound pair)
    // =====================================================================================
    private void updateIntake(double dt, boolean stopAll) {
        if (!intakeOk) return;
        double target = 0;
        feeding = false;
        backoff.update(shootHeld() && !stopAll && !shooterSuppressed());
        if (!stopAll) {
            if (releaseHeld() && !intakeHeld()) {
                target = -RELEASE_POWER;              // unjam always wins
            } else if (backoff.active()) {
                target = -INDEXER_BACKOFF_POWER;      // RT just pressed: pull pollen off the shooter
            } else if (shootHeld() && backoff.done() && shooterReady() && aimAllowsFeed()) {
                target = FEED_POWER;                  // RT held + shooter at speed: full punch
                feeding = true;
            } else if (intakeHeld() && !releaseHeld() && !shootHeld()) { // 12 Dec: while shooting, ONLY feed at speed
                target = INTAKE_POWER;                // normal intake: stores pollen
            }
        }
        // FEED = instant full punch, exactly like "Prueba de Shooter" (12 Dec: the ramp pushed the
        // pollen into the flywheel slowly, bogging it down -> weak shots). Intake still ramps.
        intakePower = feeding ? target : ramp(intakePower, target, INTAKE_ACCEL_PER_S * dt);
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
        shooterOn = shootHeld() && !stopAll && !shooterSuppressed(); // rows 3-4: no shooting
        if (!shooterOk) return;

        if (SHOT_TUNING && shooterOn) {
            double ry = -ops().right_stick_y; // up = faster
            if (Math.abs(ry) > 0.6) shotTrim = Range.clip(shotTrim + Math.signum(ry) * SPEED_TRIM_RATE_TPS * dt,
                    -SPEED_TRIM_MAX_TPS, SPEED_TRIM_MAX_TPS);
        }
        shooterTarget = desiredShooterSpeed();
        shooterCtl.update(shooterOn ? shooterTarget : 0, dt); // regulates the power to hold the speed
    }

    /** Target speed (ticks/s): from the shot map by distance, else SHOOTER_SPEED_TPS; plus trim. */
    private double desiredShooterSpeed() {
        double sp = SHOOTER_SPEED_TPS;
        aimDistance = localizer.known() ? localizer.distanceToAim() : -1;
        if (ops().right_bumper) return FIXED_RB_TPS;   // plan B: fixed speeds, no map
        if (ops().left_bumper) return FIXED_LB_TPS;
        if (cornerMode != 0) return Math.max(0, cornerSpeedTps());
        if (AUTO_SHOOTER_POWER && aimDistance >= 0 && SHOT_SPEED_TPS.length == SHOT_DIST_IN.length) {
            sp = table(SHOT_DIST_IN, SHOT_SPEED_TPS, aimDistance);
        }
        return Math.max(0, sp + shotTrim);
    }

    /** Linear interpolation in a table (w increasing); the end values outside it. */
    private static double table(double[] w, double[] p, double widthPx) {
        if (widthPx <= w[0]) return p[0];
        for (int i = 1; i < w.length; i++) {
            if (widthPx <= w[i]) return p[i - 1] + (p[i] - p[i - 1]) * (widthPx - w[i - 1]) / (w[i] - w[i - 1]);
        }
        return p[p.length - 1];
    }

    /** While auto-aiming, only feed once the turret is on target. */
    private boolean aimAllowsFeed() {
        if (!FEED_ONLY_WHEN_ALIGNED || !aiming || cornerMode != 0) return true; // 12 Dec: B fixed spots ALWAYS feed
        return !turretClipped && Math.abs(turret1.getCurrent() - turret1.getTarget()) <= ON_TARGET_DEG;
    }

    /** True if the turret wants to go past its limit (the robot itself has to turn). */
    private boolean turretAtLimit() {
        return turretOk && turretClipped;
    }

    private boolean shooterReady() {
        return shooterOk && shooterOn && shooterCtl.ready();
    }

    // =====================================================================================
    // Sensors (next upgrades)
    // =====================================================================================
    private void updateSensors() {
        // vision.update() runs at the top of the loop; odometry.update() at the top of drive()
    }

    // =====================================================================================
    // Lights + telemetry
    // =====================================================================================
    /** GO EASY lighting, highest priority first (see StatusLights). */
    private StatusLights.RobotState chooseLights(boolean stopAll) {
        if (stopAll) return StatusLights.RobotState.EMERGENCY_STOP;
        if (odometry != null && odometry.getHealth() == Odometry.Health.CALIBRATING)
            return StatusLights.RobotState.CALIBRATING;
        if (turretOutOfRange()) return StatusLights.RobotState.TURRET_OUT_OF_RANGE; // turn the robot!
        if (sensorFault()) return StatusLights.RobotState.FAULT;
        if (inNoShootZone()) return StatusLights.RobotState.NO_SHOOT_ZONE;     // too close to shoot
        if (feeding) return StatusLights.RobotState.SHOOTING;
        if (shooterReady()) return StatusLights.RobotState.READY_TO_SHOOT;
        if (shooterOn && shooterOk) return StatusLights.RobotState.SPINNING_UP;
        if (intakePower > 0.05) return StatusLights.RobotState.INTAKING;
        return isStarted() ? StatusLights.RobotState.DRIVING : StatusLights.RobotState.IDLE;
    }

    /** Auto-aim on, position known, and the hive is outside the turret's cable limits. */
    private boolean turretOutOfRange() {
        return cornerMode == 0 && aiming && turretClipped;   // 12 Dec: never in the B fixed spots
    }

    private boolean sensorFault() {
        if (vision != null && !vision.isConnected()) return true;
        // recentFault(): also shows a short, already-handled dropped read for 2 s, so it is seen
        // Red only for faults that can cost position: pods not detected, or a dropped read longer than
        // the grace time. Short dropped reads are harmless (counted on the Driver Hub only).
        if (!USE_ODOMETRY || !ODOMETRY_FOR_AIMING) return false;   // 12 Dec: odometry LEDs off (chassis only)
        return odometry != null && (odometry.getHealth() == Odometry.Health.FAULT
                || odometry.getHealth() == Odometry.Health.MISSING || odometry.recentSeriousFault());
    }

    private void showTelemetry(boolean stopAll) {
        if (driveOk && !driveArmed) {
            telemetry.addLine(">> MANEJO BLOQUEADO: un stick no esta en el centro. Suelta los sticks.");
            telemetry.addLine(">> Si no se desbloquea, el Driver Hub lee mal el control: usa 'Prueba de Control'.");
        }
        if (stopAll) telemetry.addLine(">> BACK: SHOOTER E INTAKE DETENIDOS");
        if (cornerMode != 0) telemetry.addData(">> ESQUINA FIJA " + cornerName(),
                "torreta %+.1f grados reales (ajuste %+.0f) | velocidad %.0f (ajuste %+.0f) | hood %.1f (ajuste %+.1f)  -> copiar a CORNER%d_*",
                cornerTurretDeg(), cTurretTrim[cornerMode], cornerSpeedTps(), cSpeedTrim[cornerMode],
                cornerHoodDeg(), cHoodTrim[cornerMode], cornerMode);
        telemetry.addData("TIRO", "robot en %s | a %.1f in de %s | mapa pide %.0f ticks/s | ciclo %.0f ms",
                localizer.known() ? localizer.robotTileName() : "?", aimDistance,
                localizer.known() ? localizer.aimTileName() : "?", shooterTarget, lastLoopMs);
        telemetry.addData("Shooter (RT / A)", !shooterOk ? "NO CONFIGURADO"
                : String.format("%s | %s | ajuste %+.0f",
                feeding ? "DISPARANDO" : shooterReady() ? "LISTO" : shooterOn ? "acelerando" : "apagado",
                shooterCtl.describe(), shotTrim));
        telemetry.addData("Intake+indexer (LT/B, X)", !intakeOk ? "NO CONFIGURADO"
                : String.format("%.2f %s", intakePower, feeding ? "ALIMENTANDO SHOOTER" : intakePower > 0.05 ? "metiendo"
                : intakePower < -0.05 ? "soltando" : ""));
        telemetry.addData("Manejo", !driveOk ? "NO CONFIGURADO"
                : (fieldMode ? "CAMPO" : "ROBOT (Pinpoint no listo)") + (slowMode ? " | LENTO (L3)" : ""));
        telemetry.addData("Rampa (D-pad arr/ab)", armOk ? arm.describe() : "falta un servo: apagada");
        telemetry.addData("Hood (RB/LB)", !hoodOk ? "NO CONFIGURADO" : deg(hood) + " arriba"
                + (hoodFromMap() ? String.format(" | del mapa (ajuste %+.1f)", hoodTrim) : " | manual"));
        if (inNoShootZone()) telemetry.addLine(String.format(">> ZONA SIN TIRO: a %.0f in del objetivo (minimo %.0f). Alejate para disparar.",
                localizer.distanceToAim(), FieldMap.MIN_SHOT_DISTANCE_IN));
        telemetry.addData("Torreta (Y sigue / D-pad)", !turretOk ? "falta un servo: apagada"
                : String.format("%s | %s | %s%s", followOn ? "SIGUE" : "MANUAL", aimSource, deg(turret1),
                turretAtLimit() ? " | FUERA DE ALCANCE: gira el robot (LED naranja)" : ""));
        telemetry.addData("Campo", !localizer.known() ? "posicion desconocida"
                : String.format("TILE %s | X %+.0f Y %+.0f in, %.0f grados | objetivo %s a %.0f in%s",
                localizer.robotTileName(), localizer.pose()[0], localizer.pose()[1], localizer.pose()[2],
                localizer.aimTileName(), aimDistance,
                handoff ? " (del autonomo)" : ""));
        telemetry.addData("Controles", controllerModeLine());
        telemetry.addData("Reset en esquina (piloto 1: B)", lastCornerReset.isEmpty()
                ? (alliance == TagVision.Alliance.BLUE ? "esquina F6 o F1 (la mas cercana)" : "esquina A1 o A6 (la mas cercana)")
                : lastCornerReset);
        if (vision != null) telemetry.addData("Tags -> posicion", localizer.status());
        if (backoff != null && backoff.active()) telemetry.addData("Indexer", "retrocediendo %.2f vueltas", backoff.turned());
        showPose();
        if (vision != null) {
            telemetry.addData("HuskyLens", !vision.isConnected() ? "NO RESPONDE"
                    : vision.hasLocTag() ? String.format("%s | %+d px | ancho %d px",
                    TagVision.describe(vision.getLocTagId()), vision.getLocXOffsetPx(), vision.getLocWidthPx())
                    : "sin tag");
        }
        telemetry.addData("LEDs", StatusLights.describe(lights.getState()));
        telemetry.addData("Control", controllerLine());
        showMissing();
        telemetry.update();
    }

    private void showControls() {
        telemetry.addLine("PILOTO 1: stick izq manejar | stick der girar | L3 lento | A 'adelante' | B (0.5 s) reset en la esquina mas cercana de nuestra pared");
        telemetry.addLine("PILOTO 2: RT disparar (mapa) | RB disparar a 1300 | LB disparar a 1175 | B fijo F6 > F1 > D6 (rojo A1 > A6 > C1) | LT intake | X soltar | Y torreta auto | D-pad rampa/torreta | BACK parar");
        telemetry.addLine("START + BACK 5 s en un control: todo en ese control (otra vez: dos pilotos)");
    }

    private boolean odometryReady() {
        return odometry != null && odometry.getHealth() == Odometry.Health.READY;
    }

    /** Robot position for debugging: +X forward, +Y left (from where the Pinpoint was zeroed). */
    private void showPose() {
        double x = odometry.getX(DistanceUnit.INCH), y = odometry.getY(DistanceUnit.INCH);
        telemetry.addData("Posicion", "X %+.1f in (%+.0f cm) | Y %+.1f in (%+.0f cm) | %+.1f grados",
                x, x * 2.54, y, y * 2.54, odometry.getHeading(AngleUnit.DEGREES));
        telemetry.addData("Pinpoint", odometry.getStatusName());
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
        return Math.abs(drv().left_stick_x) < STICK_CENTERED
                && Math.abs(drv().left_stick_y) < STICK_CENTERED
                && Math.abs(drv().right_stick_x) < STICK_CENTERED;
    }

    /** One line with what the controller is really sending: the first thing to check. */
    private String controllerLine() {
        String type;
        try {
            type = drv().type().toString();
        } catch (RuntimeException e) {
            type = "?";
        }
        return String.format("%s | izq %+.2f/%+.2f | der X %+.2f | LT %.2f RT %.2f", type,
                drv().left_stick_x, drv().left_stick_y, drv().right_stick_x,
                ops().left_trigger, ops().right_trigger);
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
