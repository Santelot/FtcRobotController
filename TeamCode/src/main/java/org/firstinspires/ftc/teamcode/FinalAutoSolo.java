package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.FieldMap.TILE_IN;
import static org.firstinspires.ftc.teamcode.FieldMap.WALL_X;

/*
 * "Final Biobuzz Dec 11 Auto Solo"
 *   Start: BLUE E6 / RED B1, BACK against the end wall (BLUE: rear wall, robot facing the audience;
 *          RED: audience wall, facing the rear), tile-centered left/right.
 *   1. Fire the preloaded pollen from the start spot.
 *   2. 2 in off the wall, slide LEFT 1 tile into column F (BLUE) / A (RED).
 *   3. Drive forward until the robot's FRONT EDGE is just PARK_INSIDE_IN inside BLUE F2 / RED A5,
 *      leaving the rest of the zone to our partner.
 */
public abstract class FinalAutoSolo extends AutoRoutine {

    public static final double OFF_WALL_IN = 2.0;
    public static final double PARK_INSIDE_IN = 1.0;        // front edge this far past the F2 / A5 line
    public static final double SOLO_MAX_POWER = 0.30;       // slow: no overshoot, no wall hits

    @Override
    protected double maxPower() { return SOLO_MAX_POWER; }

    /** Forward travel from the start to the park spot (start center 7.25 in from the end wall). */
    public static double parkForwardIn() {
        double startCenter = WALL_X - FieldMap.START_CENTER_FROM_WALL_IN;   // |y| of the start center
        double edgeLine = TILE_IN;                                           // |y| of the row 2 / row 3 line (5/4)
        double parkCenter = -(edgeLine + PARK_INSIDE_IN) + FieldMap.START_CENTER_FROM_WALL_IN; // front edge 1 in past it
        return startCenter - parkCenter;                                     // ~80.7 in
    }

    @Override
    protected double[] startPose(TagVision.Alliance a) {
        return FieldMap.soloStartPose(a);
    }

    @Override
    protected String routeText(TagVision.Alliance a) {
        return a == TagVision.Alliance.RED ? "B1 (espalda a la pared del publico): dispara, va despacio a A5 (frente 1 in dentro, resto en A4)"
                : "E6 (espalda a la pared de atras): dispara, va despacio a F2 (frente 1 in dentro, resto en F3)";
    }

    @Override
    protected void route() {
        fire();
        // 12 Dec 2026 (10:05): park again after shooting, SLOWLY (SOLO_MAX_POWER), front edge just
        // 1 in inside F2 (red A5), the rest of the robot in F3 (red A4).
        // Route from the path planner (12 Dec 10:28: 17.6 in left, clear of the flower on the wall),
        // top power 0.3 (SOLO_MAX_POWER). Same numbers for RED: the moves are in the robot's own frame,
        // so from B1 they come out mirrored automatically.
        step = "Despegando de la pared";
        driveTo(2, 0);
        step = "Hacia la columna F / A";
        driveTo(2, 17.6);
        step = "Al estacionamiento (F2 / A5)";
        driveTo(85.7, 17.6);
    }
}
