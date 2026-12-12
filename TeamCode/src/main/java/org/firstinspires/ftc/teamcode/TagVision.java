package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * TagVision: BIOBUZZ AprilTags with the DFRobot HuskyLens.
 *
 * Hardware configuration (Driver Hub): Control Hub -> I2C bus -> "HuskyLens" named "huskylens"
 *
 * The HuskyLens reports the ID that the team TAUGHT it, not the field number. Taught 11 Dec 2026
 * (same increasing order inside each group):
 *
 *   HuskyLens ID   Field tags (BIOBUZZ)    What
 *       1 - 4         34 - 37            RED  audience
 *       5 - 8         30 - 33            RED  scoring
 *       9 - 12        38 - 41            BLUE audience
 *      13 - 16        42 - 45            BLUE scoring
 *   (0 = a tag the camera has not been taught)
 *
 * The TARGET is the biggest (= closest) SCORING tag of our alliance (setAlliance). With no alliance
 * chosen, any scoring tag counts. Image: 320 x 240 px, x = 160 is the center.
 */
public class TagVision {

    public enum Alliance { RED, BLUE, ANY }

    public static final int IMAGE_CENTER_X = 160;

    /*
     * Where on the image the shooter is really pointing, in px from the image center. 0 if the
     * camera looks exactly where the shooter shoots. TUNE: if shots land consistently left or
     * right of the goal while "aligned", move this (+ = aim point to the turret's right).
     */
    public static final int AIM_OFFSET_PX = 0;

    /*
     * +1 = HuskyLens x grows to the right, as normal. (It was set to -1 for a while: the turret
     * turning away from the tag was really the TURRET direction being reversed, fixed with
     * TURRET_DIRECTION = -1 on 11 Dec 2026.) getErrorPx() > 0 means "tag is to the turret's RIGHT".
     */
    public static final int IMAGE_X_SIGN = +1;

    /* The target counts as "aligned" if its center is within this many pixels of the aim point. */
    public static final int ALIGN_TOLERANCE_PX = 12;

    /* Reading the HuskyLens over I2C is slow; only read it every this many milliseconds. */
    public static final double READ_PERIOD_MS = 50;

    private final HuskyLens huskyLens;
    private final boolean connected;
    private final ElapsedTime readTimer = new ElapsedTime();
    private HuskyLens.Block target = null;
    private HuskyLens.Block locTag = null; // biggest taught tag of ANY of the 16 (localization)
    private int tagsSeen = 0;
    private Alliance alliance = Alliance.ANY;
    private int readCount = 0;

    public TagVision(HardwareMap hardwareMap) {
        huskyLens = hardwareMap.tryGet(HuskyLens.class, "huskylens");
        connected = huskyLens != null && huskyLens.knock();
        if (connected) {
            huskyLens.selectAlgorithm(HuskyLens.Algorithm.TAG_RECOGNITION);
        }
    }

    // ------------------------------ ID table ------------------------------

    /** Field (BIOBUZZ) tag number for a HuskyLens ID, or -1 if it is not one of ours. */
    public static int fieldTagId(int huskyId) {
        if (huskyId >= 1 && huskyId <= 4) return 33 + huskyId;   // 34-37 red audience
        if (huskyId >= 5 && huskyId <= 8) return 25 + huskyId;   // 30-33 red scoring
        if (huskyId >= 9 && huskyId <= 16) return 29 + huskyId;  // 38-41 blue audience, 42-45 blue scoring
        return -1;
    }

    public static boolean isScoring(int huskyId) {
        return (huskyId >= 5 && huskyId <= 8) || (huskyId >= 13 && huskyId <= 16);
    }

    public static Alliance allianceOf(int huskyId) {
        if (huskyId >= 1 && huskyId <= 8) return Alliance.RED;
        if (huskyId >= 9 && huskyId <= 16) return Alliance.BLUE;
        return Alliance.ANY;
    }

    /** e.g. "tag 31 (ROJO anotacion)". */
    public static String describe(int huskyId) {
        int field = fieldTagId(huskyId);
        if (field < 0) return "tag sin ensenar (ID " + huskyId + ")";
        return "tag " + field + " (" + (allianceOf(huskyId) == Alliance.RED ? "ROJO" : "AZUL")
                + (isScoring(huskyId) ? " anotacion" : " publico") + ")";
    }

    // ------------------------------ reading ------------------------------

    public boolean isConnected() {
        return connected;
    }

    public void setAlliance(Alliance a) {
        alliance = a;
    }

    public Alliance getAlliance() {
        return alliance;
    }

    /** Call once per loop. Reads the camera at most every READ_PERIOD_MS. */
    public void update() {
        if (!connected || readTimer.milliseconds() < READ_PERIOD_MS) return;
        readTimer.reset();

        HuskyLens.Block[] blocks = huskyLens.blocks();
        tagsSeen = blocks.length;
        readCount++;

        HuskyLens.Block nearest = null;
        for (HuskyLens.Block block : blocks) {
            if (block.id < 1 || block.id > 16) continue;
            if (nearest == null || block.width > nearest.width) nearest = block;
        }
        locTag = nearest;

        HuskyLens.Block best = null;
        for (HuskyLens.Block block : blocks) {
            if (!isScoring(block.id)) continue;
            if (alliance != Alliance.ANY && allianceOf(block.id) != alliance) continue;
            if (best == null || block.width > best.width) best = block;
        }
        target = best;
    }

    /** Goes up by one every time the camera is actually read (to act once per new picture). */
    public int getReadCount() {
        return readCount;
    }

    public boolean hasTarget() {
        return target != null;
    }

    public int getTagsSeen() {
        return tagsSeen;
    }

    /** HuskyLens (taught) ID of the target tag, or -1 if none. */
    public int getTargetId() {
        return target == null ? -1 : target.id;
    }

    /** BIOBUZZ field number of the target tag, or -1 if none. */
    public int getTargetFieldId() {
        return target == null ? -1 : fieldTagId(target.id);
    }

    /** Pixels between the tag and the aim point. Negative = tag is to the turret's LEFT. */
    public int getErrorPx() {
        return target == null ? 0 : IMAGE_X_SIGN * (target.x - IMAGE_CENTER_X) - AIM_OFFSET_PX;
    }

    /** Width of the tag in pixels. Bigger = closer. */
    public int getWidthPx() {
        return target == null ? 0 : target.width;
    }

    // ---------- Localization: the nearest taught tag, whichever it is ----------
    public boolean hasLocTag() {
        return locTag != null;
    }

    /** HuskyLens ID (1-16) of the nearest taught tag, or -1. */
    public int getLocTagId() {
        return locTag == null ? -1 : locTag.id;
    }

    /** Pixels from the picture's center to that tag, + = to the turret's RIGHT (no AIM_OFFSET). */
    public int getLocXOffsetPx() {
        return locTag == null ? 0 : IMAGE_X_SIGN * (locTag.x - IMAGE_CENTER_X);
    }

    public int getLocWidthPx() {
        return locTag == null ? 0 : locTag.width;
    }

    public boolean isAligned() {
        return target != null && Math.abs(getErrorPx()) <= ALIGN_TOLERANCE_PX;
    }
}
