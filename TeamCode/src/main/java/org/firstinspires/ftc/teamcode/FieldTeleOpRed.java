package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Final Biobuzz Dec11 RED - see FieldTeleOp.java. */
@Disabled  // 12 Dec: replaced by SimpleTeleOpRed (same name)
@TeleOp(name = "Final Biobuzz Dec11 RED OLD", group = "Final")
public class FieldTeleOpRed extends FieldTeleOp {
    @Override
    protected TagVision.Alliance programAlliance() {
        return TagVision.Alliance.RED;
    }
}
