package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Final Biobuzz Dec 11 Auto Duo BLUE - see FinalAutoDuo.java. */
@Autonomous(name = "Final Biobuzz Dec 11 Auto Duo BLUE", group = "Final", preselectTeleOp = "Final Biobuzz Dec11 BLUE")
public class FinalAutoDuoBlue extends FinalAutoDuo {
    @Override
    protected TagVision.Alliance programAlliance() {
        return TagVision.Alliance.BLUE;
    }
}
