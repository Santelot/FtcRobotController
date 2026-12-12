package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * "Final Biobuzz Dec 11 Auto Minimal F1 Wait" (12 Dec 2026) - park only, no shooting.
 *   Start: BLUE F1 / RED A6, tile-centered, back against our alliance wall (center 7.25 in from it),
 *          facing into the field.
 *   1. Wait WAIT_S (15 s) so our partner can do its autonomous.
 *   2. 1 in forward, then slide RIGHT, slowly (0.3), to where Auto Minimal ends, 2 in short of it
 *      (Auto Minimal center = 18.8 in from the field's middle line toward the audience; this one stops
 *      at 20.8 in): the robot ends at the edge of F3 / A4.
 */
public abstract class FinalAutoF1Wait extends AutoRoutine {

    public static final double WAIT_S = 15.0;
    public static final double FORWARD_IN = 1.0;
    public static final double RIGHT_IN = 38.1;       // F1 center (58.9) -> 20.8 from the middle line
    public static final double F1W_MAX_POWER = 0.30;

    @Override
    protected double maxPower() { return F1W_MAX_POWER; }

    @Override
    protected double[] startPose(TagVision.Alliance a) {
        double x = FieldMap.WALL_X - FieldMap.START_CENTER_FROM_WALL_IN;
        double y = FieldMap.tileCenter(5, 0)[1];                   // row 1 center (-58.9)
        if (a == TagVision.Alliance.BLUE) return new double[]{x, y, 180};
        if (a == TagVision.Alliance.RED) return new double[]{-x, -y, 0};
        return null;
    }

    @Override
    protected String routeText(TagVision.Alliance a) {
        return String.format(a == TagVision.Alliance.RED
                ? "A6: espera %.0f s, 1 in adelante, %.1f in a la DERECHA -> orilla de A4"
                : "F1: espera %.0f s, 1 in adelante, %.1f in a la DERECHA -> orilla de F3", WAIT_S, RIGHT_IN);
    }

    @Override
    protected void route() {
        ElapsedTime w = new ElapsedTime();
        while (opModeIsActive() && w.seconds() < WAIT_S) {
            step = String.format("Esperando %.1f s", WAIT_S - w.seconds());
            tick();
        }
        step = "Despegando de la pared";
        driveTo(FORWARD_IN, 0);
        step = "A la orilla de F3 / A4";
        driveTo(FORWARD_IN, -RIGHT_IN);   // negative left = RIGHT
    }
}
