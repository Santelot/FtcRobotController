package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** F1 / A6, wait 15 s, park at the edge of F3 / A4 - see FinalAutoF1Wait.java. */
@Autonomous(name = "Final Biobuzz Dec 11 Auto Minimal F1 Wait RED", group = "Final", preselectTeleOp = "Final Biobuzz Dec11 RED")
public class FinalAutoF1WaitRed extends FinalAutoF1Wait {
    @Override
    protected TagVision.Alliance programAlliance() {
        return TagVision.Alliance.RED;
    }
}
