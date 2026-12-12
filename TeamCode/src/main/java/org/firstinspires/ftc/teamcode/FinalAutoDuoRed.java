package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Final Biobuzz Dec 11 Auto Duo RED - see FinalAutoDuo.java. */
@Autonomous(name = "Final Biobuzz Dec 11 Auto Duo RED", group = "Final", preselectTeleOp = "Final Biobuzz Dec11 RED")
public class FinalAutoDuoRed extends FinalAutoDuo {
    @Override
    protected TagVision.Alliance programAlliance() {
        return TagVision.Alliance.RED;
    }
}
