package org.firstinspires.ftc.teamcode;

/*
 * "Final Biobuzz Dec 11 Auto F1 Shoot" (12 Dec 2026)
 *   Start: BLUE F1 / RED A6, tile-centered, back against our alliance wall, facing into the field
 *          (same spot as "Auto Minimal F1 Wait").
 *   1. Wait until 12 s after PLAY (our partner goes first).
 *   2. Fire the preloads with FIXED numbers - the B-button F1 spot that works in the TeleOp:
 *      1300 ticks/s, hood 11 deg, turret aimed at our hive cell nearest this half (BLUE D3 / RED C4, the same spot turned 180 deg):
 *      from this start that is TURRET_REAL_DEG = 41.9 deg to the RIGHT (real degrees).
 *   3. Park like "Auto Minimal F1 Wait": 1 in forward, 38.1 in RIGHT, slowly -> edge of F3 / A4.
 *   Timing: fire ~4-6 s (max 11) -> park ends by ~22 s (26.5 s worst case).
 */
public abstract class FinalAutoF1Shoot extends FinalAutoF1Wait {

    public static final double SHOOT_AT_S = 12.0;
    public static final double TURRET_REAL_DEG = -41.9;   // - = right. atan2 to the cell minus the robot heading
    public static final double SHOT_TPS = 1300;
    public static final double SHOT_HOOD_DEG = 11.0;

    @Override
    protected String routeText(TagVision.Alliance a) {
        return String.format(a == TagVision.Alliance.RED
                ? "A6: espera hasta %.0f s, DISPARA (torreta %.1f der., %.0f, hood %.0f), 1 in adelante, %.1f in a la DERECHA -> orilla de A4"
                : "F1: espera hasta %.0f s, DISPARA (torreta %.1f der., %.0f, hood %.0f), 1 in adelante, %.1f in a la DERECHA -> orilla de F3",
                SHOOT_AT_S, -TURRET_REAL_DEG, SHOT_TPS, SHOT_HOOD_DEG, RIGHT_IN);
    }

    @Override
    protected void route() {
        waitUntil(SHOOT_AT_S);
        fireFixed(TURRET_REAL_DEG, SHOT_TPS, SHOT_HOOD_DEG);
        step = "Despegando de la pared";
        driveTo(FORWARD_IN, 0);
        step = "A la orilla de F3 / A4";
        driveTo(FORWARD_IN, -RIGHT_IN);   // negative left = RIGHT
    }
}
