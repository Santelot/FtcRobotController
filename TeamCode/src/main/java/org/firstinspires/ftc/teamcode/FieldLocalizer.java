package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import static org.firstinspires.ftc.teamcode.RobotConfig.*;

/*
 * FieldLocalizer: where the robot is on the field (FieldMap frame), from ODOMETRY corrected by
 * APRILTAGS, and where the turret must point.
 *
 *   1. The dead wheels (Pinpoint) give the position all the time, but their error adds up.
 *   2. When the HuskyLens sees a tag, its SIZE gives the distance and its place in the picture
 *      (plus the turret angle and the robot heading) gives the direction -> an ABSOLUTE position.
 *   3. If that differs from the odometry, the TAG WINS: the odometry position is corrected toward
 *      it (TAG_TRUST per reading), so the error does not keep adding up.
 * The heading always comes from the Pinpoint's IMU (a tag only fixes X and Y).
 * The Pinpoint itself is never reset: the correction is an offset kept here.
 *
 * TAGS ONLY CORRECT THE POSITION; they never choose where the turret points. Tracking always
 * starts from odometry at the start spot (RED A4 / BLUE F3), with or without a tag in view.
 * AIM: our alliance's hive cell on the robot's half of the field (rows 1-3 -> row-3 cell,
 * rows 4-6 -> row-4 cell; RED column C, BLUE column D), see FieldMap.aimUpperHalf().
 */
public class FieldLocalizer {

    // ---------------- Tuning ----------------
    // How much of the gap to the tag's position is closed per reading. 1.0 = the tag overwrites the
    // odometry every reading; 0.6 = the tag wins within 2-3 readings (0.1-0.15 s) but one noisy
    // picture can't make the position jump.
    public static final double TAG_TRUST = 0.6;
    // A reading farther than this from the current position is ignored as a bad picture...
    public static final double MAX_JUMP_IN = 24;
    // ...unless this many in a row agree with each other (then the odometry is what is wrong).
    public static final int JUMP_CONFIRMATIONS = 4;
    public static final int MIN_TAG_WIDTH_PX = 8;     // smaller = too far / unreliable
    public static final int MAX_TAG_X_PX = 140;       // tag cut at the picture's edge: skip
    // The turret's real angle lags its command; only use a picture once the command has been
    // still this long.
    public static final double TURRET_STILL_S = 0.15;

    private final Odometry odometry;
    private double[] origin = null;                   // field pose of the Pinpoint's zero
    private TagVision.Alliance alliance = TagVision.Alliance.ANY;
    private double offsetX = 0, offsetY = 0;          // tag corrections
    private boolean aimUpper = false;                 // aiming at the row-4 cell (else row 3)
    private double tagK = TAG_DISTANCE_K;

    private int lastRead = -1;
    private double lastTurretCmd = Double.NaN;
    private final ElapsedTime turretStill = new ElapsedTime();
    private final ElapsedTime sinceFix = new ElapsedTime();
    private int fixes = 0, rejected = 0, rejectedInARow = 0;
    private double lastGapIn = 0;
    private double[] lastObs = null;
    private String lastTag = "";

    public FieldLocalizer(Odometry odometry) {
        this.odometry = odometry;
    }

    /** Where the Pinpoint's zero is on the field, and our alliance. Clears the corrections. */
    public void setOrigin(double[] origin, TagVision.Alliance a) {
        this.origin = origin;
        this.alliance = a;
        offsetX = 0;
        offsetY = 0;
        aimUpper = origin != null && origin[1] > 0;   // start half
    }

    public boolean known() {
        return RobotConfig.ODOMETRY_FOR_AIMING   // 12 Dec: position never reaches the subsystems
                && origin != null && alliance != TagVision.Alliance.ANY
                && odometry != null && odometry.getHealth() == Odometry.Health.READY;
    }

    /** Robot on the field {x in, y in, heading deg}: odometry + tag correction. */
    public double[] pose() {
        double px = odometry.getX(DistanceUnit.INCH), py = odometry.getY(DistanceUnit.INCH);
        double oh = Math.toRadians(origin[2]);
        return new double[]{
                origin[0] + px * Math.cos(oh) - py * Math.sin(oh) + offsetX,
                origin[1] + px * Math.sin(oh) + py * Math.cos(oh) + offsetY,
                FieldMap.wrapDeg(origin[2] + odometry.getHeading(AngleUnit.DEGREES))};
    }

    // =====================================================================================
    // Tags -> absolute position -> correction
    // =====================================================================================
    /** Call every loop after vision.update(). turretCmdDeg = commanded turret angle (left +). */
    public void update(TagVision vision, double turretCmdDeg) {
        if (Double.isNaN(lastTurretCmd) || Math.abs(turretCmdDeg - lastTurretCmd) > 0.05) turretStill.reset();
        lastTurretCmd = turretCmdDeg;

        if (!known() || vision == null || !vision.hasLocTag()) return;
        if (vision.getReadCount() == lastRead) return;           // once per new picture
        lastRead = vision.getReadCount();

        int id = vision.getLocTagId();

        if (turretStill.seconds() < TURRET_STILL_S) return;
        if (vision.getLocWidthPx() < MIN_TAG_WIDTH_PX || Math.abs(vision.getLocXOffsetPx()) > MAX_TAG_X_PX) return;

        double[] obs = robotFromTag(id, vision.getLocXOffsetPx(), vision.getLocWidthPx(),
                pose()[2], turretCmdDeg, tagK);
        if (obs == null) return;
        lastTag = TagVision.describe(id);
        double[] now = pose();
        double gx = obs[0] - now[0], gy = obs[1] - now[1];
        double gap = Math.hypot(gx, gy);
        lastGapIn = gap;

        if (gap > MAX_JUMP_IN) {
            // A bad picture, or the odometry really is off: accept only if several agree.
            boolean agrees = lastObs != null && Math.hypot(obs[0] - lastObs[0], obs[1] - lastObs[1]) < 6;
            rejectedInARow = agrees ? rejectedInARow + 1 : 1;
            lastObs = obs;
            if (rejectedInARow < JUMP_CONFIRMATIONS) {
                rejected++;
                return;
            }
        }
        rejectedInARow = 0;
        lastObs = obs;
        offsetX += TAG_TRUST * gx;   // the tag wins
        offsetY += TAG_TRUST * gy;
        fixes++;
        sinceFix.reset();
    }

    /**
     * Robot center {x, y} on the field from one tag: distance from its width, direction from the
     * robot heading + turret angle + where the tag is in the picture. null if not a taught tag.
     */
    public static double[] robotFromTag(int id, double xOffsetPx, double widthPx,
                                        double headingDeg, double turretDeg, double k) {
        double[] tag = FieldMap.tagPosition(id);
        if (tag == null || widthPx <= 0) return null;
        double camHeading = Math.toRadians(headingDeg + turretDeg);
        double bearing = camHeading - Math.toRadians(xOffsetPx * CAMERA_DEG_PER_PX); // + px = right
        double slant = k / widthPx;
        double dz = tag[2] - CAMERA_HEIGHT_IN;
        double flat = Math.sqrt(Math.max(slant * slant - dz * dz, 1));
        double camX = tag[0] - flat * Math.cos(bearing);
        double camY = tag[1] - flat * Math.sin(bearing);
        return new double[]{
                camX - CAMERA_FROM_TURRET_AXIS_IN * Math.cos(camHeading),
                camY - CAMERA_FROM_TURRET_AXIS_IN * Math.sin(camHeading)};
    }

    // =====================================================================================
    // Aim
    // =====================================================================================
    /** Our hive's cell on the robot's half of the field {x, y} (updates the half choice). */
    public double[] aimPoint() {
        aimUpper = FieldMap.aimUpperHalf(pose()[1], aimUpper);
        return FieldMap.cell(alliance, aimUpper);
    }

    /** Turret angle (deg, + = LEFT) that points at aimPoint(), from the turret axis (= robot center). */
    public double turretAngleToAim() {
        double[] p = pose(), t = aimPoint();
        return FieldMap.wrapDeg(Math.toDegrees(Math.atan2(t[1] - p[1], t[0] - p[0])) - p[2]);
    }

    public double distanceToAim() {
        double[] p = pose(), t = aimPoint();
        return Math.hypot(t[0] - p[0], t[1] - p[1]);
    }

    /** Tile of the aim target, e.g. "D4". */
    public String aimTileName() {
        if (alliance == TagVision.Alliance.ANY) return "?";
        double[] t = FieldMap.cell(alliance, aimUpper);
        return FieldMap.tileName(t[0], t[1]);
    }

    /** Tile the robot's center is on, e.g. "A4". */
    public String robotTileName() {
        double[] p = pose();
        return FieldMap.tileName(p[0], p[1]);
    }

    // =====================================================================================
    // Distance calibration (INIT, robot on the start spot, turret at 0)
    // =====================================================================================
    /** K that makes the tag in view give its true distance, assuming pose() is right; NaN if none. */
    public double measureK(TagVision vision, double turretDeg) {
        if (!known() || vision == null || !vision.hasLocTag()) return Double.NaN;
        double[] tag = FieldMap.tagPosition(vision.getLocTagId());
        double[] p = pose();
        double cam = Math.toRadians(p[2] + turretDeg);
        double cx = p[0] + CAMERA_FROM_TURRET_AXIS_IN * Math.cos(cam);
        double cy = p[1] + CAMERA_FROM_TURRET_AXIS_IN * Math.sin(cam);
        double dz = tag[2] - CAMERA_HEIGHT_IN;
        double slant = Math.sqrt(Math.pow(tag[0] - cx, 2) + Math.pow(tag[1] - cy, 2) + dz * dz);
        return slant * vision.getLocWidthPx();
    }

    public void setK(double k) {
        if (k > 0) tagK = k;
    }

    public double getK() {
        return tagK;
    }

    /** One line for telemetry. */
    public String status() {
        return String.format("correcciones %d (ignoradas %d) | ultima hace %.1f s, %s, diferencia %.1f in | offset %+.1f %+.1f in",
                fixes, rejected, fixes == 0 ? 0 : sinceFix.seconds(), lastTag.isEmpty() ? "-" : lastTag,
                lastGapIn, offsetX, offsetY);
    }
}
