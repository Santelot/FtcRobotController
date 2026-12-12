package org.firstinspires.ftc.teamcode;

/*
 * "Final Biobuzz Dec 11 Auto Minimal Corner" (12 Dec 2026) - park only, no shooting.
 *   Start: same as Auto Minimal / Duo: BLUE F3 / RED A4, back against our alliance wall, facing the field.
 *   1. 3 in forward (clear of the wall while sliding).
 *   2. Slide LEFT 22 in, slowly (0.3): the WHOLE robot ends inside BLUE F2 / RED A5, about 2 in
 *      past the F3 / A4 line and ~5 in short of F1 / A6 (room for the small overshoot we saw in Solo).
 */
public abstract class FinalAutoCorner extends AutoRoutine {

    public static final double OFF_WALL_IN = 3.0;
    public static final double LEFT_IN = 22.0;
    public static final double CORNER_MAX_POWER = 0.30;

    @Override
    protected double maxPower() { return CORNER_MAX_POWER; }

    @Override
    protected double[] startPose(TagVision.Alliance a) {
        return FieldMap.startPose(a);
    }

    @Override
    protected String routeText(TagVision.Alliance a) {
        return a == TagVision.Alliance.RED ? "A4 -> 3 in adelante, 22 in a la izquierda: todo el robot dentro de A5"
                : "F3 -> 3 in adelante, 22 in a la izquierda: todo el robot dentro de F2";
    }

    @Override
    protected void route() {
        step = "Despegando de la pared";
        driveTo(OFF_WALL_IN, 0);
        step = "A F2 / A5";
        driveTo(OFF_WALL_IN, LEFT_IN);
    }
}
