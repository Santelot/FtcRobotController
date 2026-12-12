package org.firstinspires.ftc.teamcode;

/*
 * FieldMap: where things are on the BIOBUZZ field, and the robot's field position handed from
 * the autonomous to the TeleOp.
 *
 * FIELD FRAME (inches, seen from above):
 *   origin = center of the field
 *   +X = from the RED alliance wall toward the BLUE alliance wall
 *   +Y = away from the audience (toward the rear wall)
 *   heading 0 = robot facing +X, counterclockwise positive (same sense as the Pinpoint)
 * Numbers from the official field CAD as used by DSIM (Offset Robotics), manual V1. The layout is
 * point-symmetric: blue = red rotated 180 degrees about the center.
 *
 * TILES (FTC naming): columns A-F along +X (A = red wall, F = blue wall), rows 1-6 along +Y
 * (row 1 = audience). Tile size = field / 6.
 * START SPOT (11 Dec 2026): RED on tile A4, BLUE on tile F3: robot centered on the tile, back
 * against our alliance wall (center 7.25 in from the wall), front into the field.
 * AIM: our alliance's hive cell in the HALF of the field the robot is in. Rows 1-3 -> the cell in
 * row 3 (RED C3, BLUE D3); rows 4-6 -> the cell in row 4 (RED C4, BLUE D4). It switches when the
 * robot's center crosses from row 3 to row 4 (with a little hysteresis).
 */
public final class FieldMap {

    private FieldMap() {}

    // ---------------- Field (CAD) ----------------
    public static final double WALL_X = 70.674;          // inside face of the alliance walls
    public static final double LOADING_ZONE_NEAR_Y = 23.907; // red zone: y 23.907..46.599 (tape included)
    public static final double HIVE_PIVOT_X = 12.75;     // red hive at -12.75, blue at +12.75, both y = 0
    public static final double HIVE_CELL_DY = 13.44;     // cell centers +-13.44 in from the pivot (plan view)
    // Our "scoring" tags (red 30-33, blue 42-45) are on each hive's REAR cell (+Y = "north").
    public static final double SCORING_CELL_Y = +HIVE_CELL_DY;

    // ---------------- Tags on the cells (localization) ----------------
    // Each cell has 4 tags on its BOTTOM face; the camera can only see the cell that is UP.
    // HuskyLens IDs: red 1-4 = tags 34-37 (south / audience cell), red 5-8 = 30-33 (north / rear),
    //                blue 9-12 = 38-41 (south), blue 13-16 = 42-45 (north).
    // >>>> PRELIMINARY: height of the tags of an UP cell above the tiles. MEASURE AND SET. <<<<
    public static final double TAG_HEIGHT_IN = 48;
    // Fine position of each tag from its cell's center {dx, dy} (in), index = HuskyLens ID - 1.
    // All 0 = every tag at the cell center (good to ~3 in). Fill in from the field drawing if needed.
    public static final double[][] TAG_OFFSET_IN = new double[16][2];

    /** Which cell (true = north / rear) a HuskyLens ID is on. */
    public static boolean tagOnNorthCell(int huskyId) {
        return (huskyId >= 5 && huskyId <= 8) || (huskyId >= 13 && huskyId <= 16);
    }

    /** Cell center {x, y} in plan view. */
    public static double[] cell(TagVision.Alliance a, boolean north) {
        double x = a == TagVision.Alliance.RED ? -HIVE_PIVOT_X : HIVE_PIVOT_X;
        return new double[]{x, north ? HIVE_CELL_DY : -HIVE_CELL_DY};
    }

    /** Field position {x, y, z} of a taught tag (HuskyLens ID 1-16), or null. */
    public static double[] tagPosition(int huskyId) {
        if (huskyId < 1 || huskyId > 16) return null;
        double[] c = cell(TagVision.allianceOf(huskyId), tagOnNorthCell(huskyId));
        double[] o = TAG_OFFSET_IN[huskyId - 1];
        return new double[]{c[0] + o[0], c[1] + o[1], TAG_HEIGHT_IN};
    }

    /** Cell that is UP when the match starts (manual Fig 10-2): red south, blue north. */
    public static boolean stagedNorthUp(TagVision.Alliance a) {
        return a == TagVision.Alliance.BLUE;
    }

    public static final double TILE_IN = 2 * WALL_X / 6;           // ~23.56 in
    public static final double START_CENTER_FROM_WALL_IN = 7.25;    // measured 11 Dec 2026
    public static final double AIM_SWITCH_HYSTERESIS_IN = 1.5;      // past mid-field before switching

    // ---------------- Robot (measured 11 Dec 2026) ----------------
    public static final double ROBOT_LENGTH_IN = 14.5;   // front to back
    public static final double ROBOT_WIDTH_IN = 16.5;    // side to side
    public static final double WHEEL_EDGE_FROM_CENTER_IN = 8.0; // side wheels' outer edge

    /** Start pose {x, y, headingDeg}: RED A4, BLUE F3, tile-centered, 7.25 in from the wall. */
    public static double[] startPose(TagVision.Alliance a) {
        double x = WALL_X - START_CENTER_FROM_WALL_IN;
        double y = TILE_IN / 2;                                      // center of row 4 (row 3: -)
        if (a == TagVision.Alliance.RED) return new double[]{-x, y, 0};      // A4, facing +X
        if (a == TagVision.Alliance.BLUE) return new double[]{x, -y, 180};   // F3, facing -X
        return null;
    }

    /*
     * NO-SHOOT RADIUS (11 Dec 2026): closer than this to the hive cell we aim at, even hood 0 is too
     * steep (D5 at 21.9 in failed, D6 at 45.5 in works). A CIRCLE around the target instead of the
     * old rows 3-4 band. 1.5 tiles = 35.3 in: blocks D5/E5/C5/E4..., allows D6, F4, B5... TUNE.
     */
    public static final double MIN_SHOT_DISTANCE_IN = 1.5 * TILE_IN;

    /** True if the robot is too close to its aim target to shoot. */
    public static boolean inNoShootZone(double distanceToTargetIn) {
        return distanceToTargetIn < MIN_SHOT_DISTANCE_IN;
    }

    /*
     * Turret correction measured on the blue upper half, WEST of the target (C6/B6/A6). It is 0 in
     * line with the target and grows sideways, so it is mirrored: + west of the target in the
     * upper half, - east of it, and the other way round in the lower half. Red = blue rotated
     * 180 deg, which keeps the sign. Returns +1 / -1.
     */
    public static int turretTrimSign(double robotX, double targetX, double targetY) {
        int side = robotX < targetX ? 1 : -1;          // west of the target = +1
        int half = targetY > 0 ? 1 : -1;               // aiming at a row-4 cell = +1
        return side * half;
    }

    /** Center {x, y} of a tile: col 0-5 = A-F, row 0-5 = 1-6. */
    public static double[] tileCenter(int col, int row) {
        return new double[]{-WALL_X + TILE_IN * (col + 0.5), -WALL_X + TILE_IN * (row + 0.5)};
    }

    /** "C4" for col 2, row 3. */
    public static String tileName(int col, int row) {
        return "" + (char) ('A' + col) + (row + 1);
    }

    /**
     * CORNER RESET pose (driver 1 holds B, 11 Dec 2026): BLUE in the F6 corner, RED in the A1 corner,
     * back against our alliance wall, front into the field (same way as the start), the side
     * against the rear (blue) / audience (red) wall.
     */
    public static double[] cornerPose(TagVision.Alliance a) {
        return cornerPose(a, a == TagVision.Alliance.RED);
    }

    /** audienceSide: BLUE F1 / RED A1 corner; otherwise BLUE F6 / RED A6. Same orientation rules. */
    public static double[] cornerPose(TagVision.Alliance a, boolean audienceSide) {
        double x = WALL_X - ROBOT_LENGTH_IN / 2, y = WALL_X - ROBOT_WIDTH_IN / 2;
        double cy = audienceSide ? -y : y;
        if (a == TagVision.Alliance.BLUE) return new double[]{x, cy, 180};
        if (a == TagVision.Alliance.RED) return new double[]{-x, cy, 0};
        return null;
    }

    /**
     * "Auto Solo" start: BLUE on E6, RED on B1, centered on the tile, BACK against the rear (blue) /
     * audience (red) wall, front facing down the field.
     */
    public static double[] soloStartPose(TagVision.Alliance a) {
        double x = tileCenter(4, 5)[0];                  // column E center
        double y = WALL_X - ROBOT_LENGTH_IN / 2;
        if (a == TagVision.Alliance.BLUE) return new double[]{x, y, -90};
        if (a == TagVision.Alliance.RED) return new double[]{-x, -y, 90};
        return null;
    }

    /** Linear interpolation in a table (w increasing); the end values outside it. */
    public static double interp(double[] w, double[] p, double x) {
        if (x <= w[0]) return p[0];
        for (int i = 1; i < w.length; i++) {
            if (x <= w[i]) return p[i - 1] + (p[i] - p[i - 1]) * (x - w[i - 1]) / (w[i] - w[i - 1]);
        }
        return p[p.length - 1];
    }

    /** FTC tile name ("A1".."F6") under a field point. */
    public static String tileName(double x, double y) {
        int col = (int) Math.floor((x + WALL_X) / TILE_IN);
        int row = (int) Math.floor((y + WALL_X) / TILE_IN);
        col = Math.max(0, Math.min(5, col));
        row = Math.max(0, Math.min(5, row));
        return "" + (char) ('A' + col) + (row + 1);
    }

    /**
     * Aim target: our hive's cell on the robot's half of the field (true = rows 4-6 / +Y cell).
     * wasUpperHalf keeps the last choice until the robot is AIM_SWITCH_HYSTERESIS_IN past the middle.
     */
    public static boolean aimUpperHalf(double robotY, boolean wasUpperHalf) {
        if (wasUpperHalf) return robotY > -AIM_SWITCH_HYSTERESIS_IN;
        return robotY > AIM_SWITCH_HYSTERESIS_IN;
    }

    /** Center of our hive (fallback aim point), {x, y}; null if no alliance. */
    public static double[] hiveCenter(TagVision.Alliance a) {
        if (a == TagVision.Alliance.RED) return new double[]{-HIVE_PIVOT_X, 0};
        if (a == TagVision.Alliance.BLUE) return new double[]{HIVE_PIVOT_X, 0};
        return null;
    }

    /** The cell our scoring tags are on, {x, y}; null if no alliance. */
    public static double[] scoringCell(TagVision.Alliance a) {
        if (a == TagVision.Alliance.RED) return new double[]{-HIVE_PIVOT_X, SCORING_CELL_Y};
        if (a == TagVision.Alliance.BLUE) return new double[]{HIVE_PIVOT_X, SCORING_CELL_Y};
        return null;
    }

    // =====================================================================================
    // AUTO -> TELEOP HAND-OFF
    // The Pinpoint keeps counting between programs as long as nobody resets it. The autonomous
    // stores where the Pinpoint's zero is on the field (= the start spot) and the alliance; the
    // field TeleOp then does NOT reset the Pinpoint and keeps using the same zero.
    // Static values live until the robot app restarts (power off / code upload).
    // =====================================================================================
    public static final double HANDOFF_MAX_AGE_S = 120; // older than this = from another match

    private static boolean handoff = false;
    private static double originX, originY, originHeadingDeg;
    private static TagVision.Alliance handoffAlliance = TagVision.Alliance.ANY;
    private static long lastTouchMs = 0;

    /** Autonomous, at PLAY: the Pinpoint's zero is this alliance's start spot. */
    public static void startHandoff(TagVision.Alliance a) {
        startHandoff(a, startPose(a));
    }

    /** Autonomous, at PLAY: the Pinpoint's zero is this field pose (other start spots). */
    public static void startHandoff(TagVision.Alliance a, double[] p) {
        if (p == null) {
            handoff = false;
            return;
        }
        originX = p[0];
        originY = p[1];
        originHeadingDeg = p[2];
        handoffAlliance = a;
        handoff = true;
        touchHandoff();
    }

    /** Autonomous, every loop: still valid (the age counts from the end of the autonomous). */
    public static void touchHandoff() {
        lastTouchMs = System.currentTimeMillis();
    }

    public static boolean handoffAvailable() {
        return handoff && (System.currentTimeMillis() - lastTouchMs) / 1000.0 < HANDOFF_MAX_AGE_S;
    }

    /** {originX, originY, originHeadingDeg} of the hand-off. */
    public static double[] handoffOrigin() {
        return new double[]{originX, originY, originHeadingDeg};
    }

    public static TagVision.Alliance handoffAlliance() {
        return handoffAlliance;
    }

    /** TeleOp, at PLAY: used once, so a later TeleOp run does not reuse an old position. */
    public static void consumeHandoff() {
        handoff = false;
    }

    // ---------------- Math ----------------
    /** Angle wrapped to -180..180 degrees. */
    public static double wrapDeg(double d) {
        while (d > 180) d -= 360;
        while (d <= -180) d += 360;
        return d;
    }
}
