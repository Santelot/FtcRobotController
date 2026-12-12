package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Final Biobuzz Dec 11 Auto Solo BLUE - see FinalAutoSolo.java. */
@Autonomous(name = "Final Biobuzz Dec 11 Auto Solo BLUE", group = "Final", preselectTeleOp = "Final Biobuzz Dec11 BLUE")
public class FinalAutoSoloBlue extends FinalAutoSolo {
    @Override
    protected TagVision.Alliance programAlliance() {
        return TagVision.Alliance.BLUE;
    }
}
