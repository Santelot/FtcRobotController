package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Park in F2 / A5 - see FinalAutoCorner.java. */
@Autonomous(name = "Final Biobuzz Dec 11 Auto Minimal Corner RED", group = "Final", preselectTeleOp = "Final Biobuzz Dec11 RED")
public class FinalAutoCornerRed extends FinalAutoCorner {
    @Override
    protected TagVision.Alliance programAlliance() {
        return TagVision.Alliance.RED;
    }
}
