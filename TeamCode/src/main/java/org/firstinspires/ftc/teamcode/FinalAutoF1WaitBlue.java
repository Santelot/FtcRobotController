package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** F1 / A6, wait 15 s, park at the edge of F3 / A4 - see FinalAutoF1Wait.java. */
@Autonomous(name = "Final Biobuzz Dec 11 Auto Minimal F1 Wait BLUE", group = "Final", preselectTeleOp = "Final Biobuzz Dec11 BLUE")
public class FinalAutoF1WaitBlue extends FinalAutoF1Wait {
    @Override
    protected TagVision.Alliance programAlliance() {
        return TagVision.Alliance.BLUE;
    }
}
