package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Park only (1 in forward, 7 in left) - see AutoPark.java. */
@Autonomous(name = "Final Biobuzz Dec 11 Auto Minimal BLUE", group = "Final", preselectTeleOp = "Final Biobuzz Dec11 BLUE")
public class AutoMinimalBlue extends AutoPark {
    @Override
    protected TagVision.Alliance programAlliance() {
        return TagVision.Alliance.BLUE;
    }
}
