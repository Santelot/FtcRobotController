package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** F1 / A6: wait to 12 s, shoot the preloads, park at the edge of F3 / A4 - see FinalAutoF1Shoot.java. */
@Autonomous(name = "Final Biobuzz Dec 11 Auto F1 Shoot BLUE", group = "Final", preselectTeleOp = "Final Biobuzz Dec11 BLUE")
public class FinalAutoF1ShootBlue extends FinalAutoF1Shoot {
    @Override
    protected TagVision.Alliance programAlliance() {
        return TagVision.Alliance.BLUE;
    }
}
