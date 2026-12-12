package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.FieldMap.TILE_IN;

/*
 * "Final Biobuzz Dec 11 Auto Duo" - for when our partner also runs an autonomous.
 *   Start: BLUE F3 / RED A4 (same spot as "Final Biobuzz Dec11 Auto"), back to our alliance wall,
 *          7.25 in from it, tile-centered, facing into the field.
 *   1. 1 in forward (off the wall), slide LEFT 2 tiles -> BLUE F1 / RED A6.
 *   2. Fire the preloaded pollen (turret, hood and speed from the shot map).
 *   3. Slide RIGHT 7 in toward BLUE F2 / RED A5 and stop.
 */
public abstract class FinalAutoDuo extends AutoRoutine {

    public static final double OFF_WALL_IN = 1.0;          // forward first, so the wheels clear the wall
    public static final double TO_SHOT_LEFT_IN = 2 * TILE_IN; // F3 -> F1 (A4 -> A6): ~47.1 in
    public static final double BACK_TOWARD_PARK_IN = 7.0;   // after shooting, toward F2 / A5

    @Override
    protected double[] startPose(TagVision.Alliance a) {
        return FieldMap.startPose(a);
    }

    @Override
    protected String routeText(TagVision.Alliance a) {
        boolean red = a == TagVision.Alliance.RED;
        return red ? "A4 -> A6, dispara, 7 in hacia A5" : "F3 -> F1, dispara, 7 in hacia F2";
    }

    @Override
    protected void route() {
        step = "Despegando de la pared";
        driveTo(OFF_WALL_IN, 0);
        step = "A la esquina (BLUE F1 / RED A6)";
        driveTo(OFF_WALL_IN, TO_SHOT_LEFT_IN);
        fire();
        step = "7 in hacia F2 / A5";
        driveTo(OFF_WALL_IN, TO_SHOT_LEFT_IN - BACK_TOWARD_PARK_IN);
    }
}
