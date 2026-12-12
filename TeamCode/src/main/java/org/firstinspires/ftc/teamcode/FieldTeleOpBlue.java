package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Final Biobuzz Dec11 BLUE - see FieldTeleOp.java. */
@Disabled  // 12 Dec: replaced by SimpleTeleOpBlue (same name)
@TeleOp(name = "Final Biobuzz Dec11 BLUE OLD", group = "Final")
public class FieldTeleOpBlue extends FieldTeleOp {
    @Override
    protected TagVision.Alliance programAlliance() {
        return TagVision.Alliance.BLUE;
    }
}
