package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Final Biobuzz Dec 11 Auto Solo RED - see FinalAutoSolo.java. */
@Autonomous(name = "Final Biobuzz Dec 11 Auto Solo RED", group = "Final", preselectTeleOp = "Final Biobuzz Dec11 RED")
public class FinalAutoSoloRed extends FinalAutoSolo {
    @Override
    protected TagVision.Alliance programAlliance() {
        return TagVision.Alliance.RED;
    }
}
