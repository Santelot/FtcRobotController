package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotorSimple;

/*
 * RobotConfig - ONE place for everything the new robot's programs share.
 *
 * Used by:  "Revision de Cableado" (WiringCheckAuto)  and  "Robot Nuevo TeleOp" (NewRobotTeleOp).
 * Fix a direction, a servo ZERO or a name HERE and every program picks it up.
 *
 * DRIVER HUB CONFIGURATION (names must match letter by letter)
 *
 *   Expansion Hub  Motor 0  back_right      goBILDA 5202/3/4 series
 *                  Motor 1  front_right     goBILDA 5202/3/4 series
 *                  Motor 2  front_left      goBILDA 5202/3/4 series
 *                  Motor 3  back_left       goBILDA 5202/3/4 series
 *   Control Hub    Motor 0  shooter         goBILDA 5202/3/4 series
 *                  Motor 1  intake          (suggested port - any free port works)
 *                  Motor 2  indexer         (suggested port - any free port works)
 *   Servos (hub where they are plugged in):
 *                  Servo 0  arm_servo_1     Servo
 *                  Servo 5  arm_servo_2     Servo
 *                  Servo 1  turret_servo_1  Servo
 *                  Servo 4  turret_servo_2  Servo
 *                  Servo 2  hood_servo      Servo  (suggested port - any free port works)
 *   Control Hub I2C:
 *                  Bus 0    imu             (already there)
 *                  Bus 1    prism           goBILDA Prism RGB LED Driver
 *                  Bus 2    huskylens       HuskyLens           (only when USE_HUSKYLENS = true)
 *                  Bus 3    pinpoint        goBILDA Pinpoint    (only when USE_ODOMETRY = true)
 *
 * Servos are set in DEGREES from their ZERO (the start pose). See the SERVOS section.
 */
public final class RobotConfig {

    private RobotConfig() {}

    // ======================= Hardware names =======================
    public static final String FRONT_LEFT = "front_left";         // Expansion Hub motor 2
    public static final String BACK_LEFT = "back_left";           // Expansion Hub motor 3
    public static final String FRONT_RIGHT = "front_right";       // Expansion Hub motor 1
    public static final String BACK_RIGHT = "back_right";         // Expansion Hub motor 0
    public static final String SHOOTER = "shooter";               // Control Hub motor 0
    public static final String INTAKE = "intake";                 // Control Hub, free port
    public static final String INDEXER = "indexer";               // Control Hub, free port
    public static final String ARM_SERVO_1 = "arm_servo_1";       // servo port 0
    public static final String ARM_SERVO_2 = "arm_servo_2";       // servo port 5
    public static final String TURRET_SERVO_1 = "turret_servo_1"; // servo port 1
    public static final String TURRET_SERVO_2 = "turret_servo_2"; // servo port 4
    public static final String HOOD_SERVO = "hood_servo";         // free servo port

    // ======================= Motor directions =======================
    // Flipped after the first wiring check (10 Dec 2026): the robot drove BACKWARDS with the
    // usual goBILDA layout (left REVERSE), so on this robot the RIGHT side gets REVERSE.
    // If the wiring check says a wheel "gira al reves", flip ITS direction here (not the wiring).
    public static final DcMotorSimple.Direction FRONT_LEFT_DIR = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction BACK_LEFT_DIR = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction FRONT_RIGHT_DIR = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction BACK_RIGHT_DIR = DcMotorSimple.Direction.REVERSE;

    public static final DcMotorSimple.Direction SHOOTER_DIR = DcMotorSimple.Direction.FORWARD;

    // Intake + indexer are mechanically bound and must spin OPPOSITE with the SAME power.
    // That is done by giving them opposite directions here and ALWAYS sending both the exact
    // same power command (both programs only drive them through one shared method).
    // If the wiring check says they fight each other (neither turns), flip INDEXER_DIR.
    // If they turn together but pollen goes OUT when it should go IN, flip BOTH.
    // Both flipped after the first wiring check (10 Dec 2026): they spun the wrong way.
    public static final DcMotorSimple.Direction INTAKE_DIR = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction INDEXER_DIR = DcMotorSimple.Direction.FORWARD;

    // ---------- Shooter SPEED control (ShooterController.java), 11 Dec 2026 ----------
    // The shooter is driven to a TARGET SPEED in encoder ticks/s, not a fixed power.
    // Feed-forward: power per tick/s at 12 V. goBILDA motors free-spin ~2,800 ticks/s at 12 V, a loaded
    // flywheel a bit less -> 1/2600. If the speed always settles BELOW target before the I term
    // catches up, raise it a little; if it overshoots on spin-up, lower it.
    public static final double SHOOTER_KF = 1.0 / 2600;
    // 12 Dec: 0.0006 -> 0.0015. Diagnostic: holding 1300 needs only ~0.6 power, so after each pollen the
    // wheel can recover much faster with the 40% headroom it has.
    public static final double SHOOTER_KP = 0.0015;
    // 12 Dec: ONE POLLEN AT A TIME. Feeding stops the moment the RAW speed falls DROP below the target
    // (a pollen just went through) and only restarts once it is back within RECOVER for RECOVER_S.
    public static final double FEED_DROP_TPS = 40;
    public static final double FEED_RECOVER_TPS = 20;
    public static final double FEED_RECOVER_S = 0.15;      // extra power per tick/s below target (recovery after a shot)
    public static final double SHOOTER_KI = 0.0010;      // slow correction per (tick/s x s)
    public static final double SHOOTER_I_MAX = 0.25;     // most the slow correction may add/remove
    public static final double SHOOTER_I_ZONE_TPS = 300; // only learn when this close to the target
    public static final double SHOOTER_ACCEL_TPS2 = 2500;// spin-up rate of the target (0 -> 2500 in 1 s)
    public static final double SHOOTER_READY_TOL_TPS = 50;   // "at speed" = within this of the target
    public static final double SHOOTER_READY_HOLD_S = 0.10;  // ...for this long
    public static final double SHOOTER_VELOCITY_FILTER = 0.5; // 0-1 smoothing of the speed reading
    public static final double SHOOTER_TICKS_PER_MOTOR_REV = 28; // goBILDA: only for the RPM shown on screen
    public static final double NOMINAL_VOLTS = 12.0;

    // ---------- Indexer back-off (IndexerBackoff.java), added 11 Dec 2026 ----------
    // When the shoot trigger is pressed, intake + indexer first turn OUTWARD (same way as X) until
    // the indexer has turned this much, so no pollen touches the shooter while it spins up.
    // Feeding is blocked until this is done. TUNE both numbers.
    public static final double INDEXER_BACKOFF_TURNS = 0.35;     // turns of the indexer motor's output shaft
    // Encoder counts per output-shaft turn of the indexer motor (goBILDA 5203 series):
    // 1150 rpm 145.1 | 435 rpm 384.5 | 312 rpm 537.7 | 223 rpm 751.8 | 117 rpm 1425.1 | 6000 rpm 28
    public static final double INDEXER_TICKS_PER_REV = 537.7;    // TODO: set to the real motor
    public static final double INDEXER_BACKOFF_POWER = 0.40;     // same as X (release)
    public static final double INDEXER_BACKOFF_TIMEOUT_S = 0.6;  // ends anyway (e.g. encoder unplugged)

    // ======================= SERVOS (all in DEGREES) =======================
    // Servo models: arm + turret = goBILDA 2000 Series (300 deg). Hood = goBILDA 2000 Series
    // 5-Turn, 25-2 Torque (1800 deg). Both: 500-2500 us, CLOCKWISE (seen from the horn) as the
    // signal increases. DegreeServo.java does the conversion; nothing below is in 0-1 units.
    //
    // Every servo setting comes in two separate groups:
    //   POSITION  - ZERO, direction, limits: WHERE the mechanism may be.
    //   STRENGTH  - speed (deg/s): HOW HARD it is driven there. A goBILDA servo always uses its
    //               full torque to hold a position; code cannot lower that torque. What code CAN
    //               limit is how fast it moves (a slower move hits softer) and whether it is
    //               powered at all (DegreeServo.release() makes it go limp).
    //
    // ZERO = the mechanism's physical START pose = 0 deg in code. Servos have no position sensor,
    // so the code cannot read where a servo is: ZERO is the servo angle that matches the start
    // pose (0-300 for standard servos, 0-1800 for the 5-turn hood). Found with the
    // "Calibracion de Servos" OpMode. Calibrated 10 Dec 2026.
    // The first command after PLAY sends each servo straight to ZERO (that one move cannot be
    // slowed down), so ZERO must match the start pose or the piece will jump.
    //
    // Direction: +1 = positive degrees turn the servo CLOCKWISE (seen from the horn),
    //            -1 = COUNTERCLOCKWISE.

    // ---------- Flower RAMP (arm_servo_1 + arm_servo_2). ZERO = RAISED; positive = LOWERED ----------
    // POSITION
    public static final double ARM_1_ZERO_DEG = 125;   // calibrated 10 Dec 2026
    // arm_servo_2 sits near the END of its travel (300). Mirrored, that leaves only ~5 deg for
    // the arm to go UP past its start pose; the code limits BOTH arm servos to that automatically.
    public static final double ARM_2_ZERO_DEG = 295;   // calibrated 10 Dec 2026
    public static final int ARM_1_DIRECTION = +1;      // flip if the arm goes UP when it should go DOWN
    // true = the two servos face each other (one each side) -> arm_servo_2 turns the opposite way.
    public static final boolean ARM_SERVOS_MIRRORED = true;
    // Trim: servo degrees per arm degree. The two arms must move the SAME amount; the code sends
    // both the same degrees, so if one side still moves more (horn, linkage), lower ITS scale.
    // Example: left moves 12 deg when right moves 10 -> left scale = 10 / 12 = 0.83.
    public static final double ARM_1_SCALE = 1.00;
    public static final double ARM_2_SCALE = 1.00;
    public static final double ARM_MIN_DEG = 0;        // zero IS raised: it never goes above it
    public static final double ARM_MAX_DEG = 125;      // most it may LOWER: covers P2 (servo 1 goes 125 deg from its zero)
    // ---- RAMP POSITIONS (ArmControl.java), as SERVO ANGLES shown by "Calibracion de Servos" ----
    // ZERO = start of the match (ARM_x_ZERO_DEG above). P1 = resting during the match (all programs
    // go there at PLAY; = the old 25-deg-lowered position). P2 = lowered, measured 11 Dec 2026.
    // P1 doubled 11 Dec 2026 (it covered the camera): was 25 deg from ZERO (150 / 270), now 50.
    // 12 Dec 2026 (competition): P1 = ZERO again (125 / 295) - the lowered P1 hurt the robot's reach.
    public static final double ARM_1_P1_SERVO_DEG = 125;
    public static final double ARM_2_P1_SERVO_DEG = 295;
    public static final double ARM_1_P2_SERVO_DEG = 250;
    public static final double ARM_2_P2_SERVO_DEG = 175;
    // STRENGTH
    // Raised 11 Dec 2026 (was 40). Both ramp servos start and finish TOGETHER (ArmControl gives
    // each a speed in proportion to its own travel), so the ramp is never twisted. Lower if the
    // ramp slams; goBILDA 2000 servos top out around 250-300 deg/s unloaded.
    public static final double ARM_SPEED_DEG_S = 150;

    // ---------- Turret (turret_servo_1 + turret_servo_2). Positive degrees = turret LEFT ----------
    // Both servos drive ONE shared gear: they ALWAYS turn in the SAME direction with the same
    // target, speed and limits (enforced in RobotServos.turretPair; there is no setting that can
    // make them turn opposite ways - that would force the gear).
    // POSITION
    public static final double TURRET_1_ZERO_DEG = 170; // calibrated 10 Dec 2026 (turret centered)
    public static final double TURRET_2_ZERO_DEG = 170; // calibrated 10 Dec 2026 (turret centered)
    // BOTH servos. -1 since 11 Dec 2026: a HIGHER servo angle turns the turret CLOCKWISE seen from
    // above (to the robot's RIGHT; the cable limit at 290 is the clockwise one), so "+ = left" in
    // code needs -1. With +1 the auto-aim turned WITH the chassis instead of against it, and the
    // old tag-centering turned away from the tag. CHECK: D-pad LEFT (follow OFF) = turret to the LEFT.
    public static final int TURRET_DIRECTION = -1;
    // MEASURED 12 Dec 2026: at the clockwise cable limit (command -120) the turret really points
    // 90 deg right -> it turns 0.75 real deg per commanded deg. Used by the FIXED CORNER mode
    // (FieldTeleOp). Automatic aiming still uses 1:1 + the map corrections (tuned that way).
    public static final double TURRET_REAL_PER_CMD = 90.0 / 120.0;
    // CABLE LIMITS, in SERVO degrees as "Calibracion de Servos" shows them (11 Dec 2026):
    // the cables stop the turret at servo 0 deg one way and 290 deg the other. With ZERO 170 this
    // is -170 .. +120 deg from center. Used by every program (auto-aim, manual, calibration).
    // 0 deg is also the servo's own end (500 us): the code can't go below it.
    public static final double TURRET_MIN_SERVO_DEG = 0;
    public static final double TURRET_MAX_SERVO_DEG = 290;
    // STRENGTH (unchanged)
    public static final double TURRET_SPEED_DEG_S = 40;        // manual D-pad and tests
    // Automatic aiming: as fast as the servos go (goBILDA 2000 ~ 300 deg/s unloaded). Lower if the
    // turret overshoots or the gear jumps. Both servos always get the same speed.
    public static final double TURRET_TRACK_SPEED_DEG_S = 300;

    // ---------- Hood (hood_servo, 5-TURN). Positive degrees = hood UP, away from the frame ----------
    // POSITION. From ZERO the hood may ONLY turn away from the frame, up to 1/4 turn (90 deg).
    // The 0 deg lower limit is what blocks the turn toward the frame.
    public static final double HOOD_RANGE_DEG = DegreeServo.FIVE_TURN_RANGE_DEG; // 1800 deg, 0.9 deg/us
    // Calibrated 10 Dec 2026 as "173" on the old 300-deg scale = 1653 us = 1038 deg on the 5-turn scale.
    public static final double HOOD_ZERO_DEG = 1038;
    // -1 since the test of 11 Dec 2026 (hood connected to the mechanism): with +1, raising the
    // hood value moved it DOWN into the robot. So on this robot "up" = signal DOWN.
    // (On 10 Dec, with the hood disconnected, -1 looked wrong; the connected test wins.)
    public static final int HOOD_DIRECTION = -1;
    public static final double HOOD_MIN_DEG = 0;        // never below ZERO = never clockwise
    public static final double HOOD_MAX_DEG = 90;       // final position: 1/4 turn
    // STRENGTH
    public static final double HOOD_SPEED_DEG_S = 27;

    // ======================= Sensors (NEXT UPGRADES - ready, switched off) =======================
    // Odometry: goBILDA Pinpoint + 2 pods. Before turning it on, set the pod type, directions and
    // offsets in Odometry.java (it currently assumes goBILDA 4-Bar pods) and add "pinpoint" to
    // the configuration.
    // ON since 11 Dec 2026 (auto "Auto: Estacionar" + "Robot Nuevo TeleOp Campo" always use it).
    // Here it also adds the Pinpoint check to "Revision de Cableado" and the position line to
    // "Robot Nuevo TeleOp" (its driving does not change).
    // 12 Dec 2026 (competition): odometry ONLY FOR THE CHASSIS.
    //   USE_ODOMETRY = true ......... Pinpoint on: field-oriented driving, autos drive with it.
    //   ODOMETRY_FOR_AIMING = false . subsystems never use the position: no auto turret aim, no shot map
    //                                 by distance, no no-shoot zone, no odometry LEDs. Shooting = B fixed
    //                                 spots, RB / LB fixed speeds, manual turret. Autos aim from the
    //                                 route's planned position. Set true to connect it all again.
    public static final boolean USE_ODOMETRY = true;
    public static final boolean ODOMETRY_FOR_AIMING = false;

    // ---------- LEDs: GO EASY lighting (StatusLights.java) ----------
    public static final boolean LEDS_ENABLED = true;   // false = LEDs off, nothing sent to the Prism
    // Match-safe: no moving background (IDLE / DRIVING / AUTONOMOUS = calm deep purple), status
    // colors unchanged, brightness capped at 50 %. Turn on if needed for match rules.
    public static final boolean LED_MATCH_SAFE = false;
    // 0-100. Spec preview is 100 %; start lower and raise only if wiring, current and rules allow.
    public static final int LED_BRIGHTNESS = 60;
    // Number of LEDs on the strip. 0 = keep the Prism's own setting (shown in "Prueba de LEDs").
    // 36 = two 6 + two 12 strips, symmetric; LED 1-18 = left side, 19-36 = right side (11 Dec 2026).
    public static final int LED_STRIP_LENGTH = 36;

    // HuskyLens AI camera (AprilTags). Before turning it on, add "huskylens" to the configuration
    // and teach the camera its tags (see TagVision.java).
    // ON since 11 Dec 2026: tags taught (see TagVision.java for the ID table). Used for turret
    // aiming and shooter power in "Robot Nuevo TeleOp Campo".
    // OFF since 11 Dec 2026 (competition day): uncalibrated tag distance/height made every tag
    // reading pull the position wrong. Pure odometry + B corner reset in "Final Biobuzz Dec11".
    public static final boolean USE_HUSKYLENS = false;

    // ---------- HuskyLens geometry (FieldLocalizer.java), measured 11 Dec 2026 ----------
    public static final double CAMERA_HEIGHT_IN = 13.0;           // lens above the floor tiles
    public static final double CAMERA_FROM_TURRET_AXIS_IN = 4.75; // lens in front of the turret's axis
    // (turret axis = robot center)
    // Degrees per pixel across the picture (HuskyLens ~ 64 deg over 320 px). TUNE.
    public static final double CAMERA_DEG_PER_PX = 0.2;
    // Distance from tag size: slant distance (in) = TAG_DISTANCE_K / tag width (px).
    // PRELIMINARY (pinhole estimate). Calibrate in the field TeleOp's INIT: robot on the start
    // spot, a tag in view, the screen shows the measured K; RB uses it; copy it here.
    public static final double TAG_DISTANCE_K = 900;
}
