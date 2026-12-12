package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Streamlined competition TeleOp - see SimpleTeleOp.java. */
@TeleOp(name = "Final Biobuzz Dec11 RED", group = "Final")
public class SimpleTeleOpRed extends SimpleTeleOp {
    @Override
    protected TagVision.Alliance programAlliance() {
        return TagVision.Alliance.RED;
    }
}
