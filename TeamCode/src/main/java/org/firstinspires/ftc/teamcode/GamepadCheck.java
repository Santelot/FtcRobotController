package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

/*
 * "Prueba de Control" - shows EVERYTHING gamepad 1 and gamepad 2 send, and moves NOTHING.
 *
 * Use it whenever the robot does something no button asked for. Each stick at rest must read
 * 0.00 and each trigger 0.00; moving ONE thing must change ONLY its own line.
 * If pressing LT changes "Stick der X", the Driver Hub is not reading the controller as a
 * standard one (wrong mode or unsupported model): fix the controller, not the code.
 */
@TeleOp(name = "Prueba de Control", group = "Diagnostico")
public class GamepadCheck extends LinearOpMode {

    @Override
    public void runOpMode() {
        telemetry.addLine("PRUEBA DE CONTROL - no mueve nada. Dale PLAY.");
        telemetry.update();
        waitForStart();
        while (opModeIsActive()) {
            show("GAMEPAD 1", gamepad1);
            telemetry.addLine("");
            show("GAMEPAD 2", gamepad2);
            telemetry.update();
            sleep(50);
        }
    }

    private void show(String title, Gamepad g) {
        String type;
        try {
            type = g.type().toString();
        } catch (RuntimeException e) {
            type = "?";
        }
        telemetry.addLine(title + "  (tipo detectado: " + type + ")");
        telemetry.addLine(String.format("Stick izq X / Y : %+.2f / %+.2f", g.left_stick_x, g.left_stick_y));
        telemetry.addLine(String.format("Stick der X / Y : %+.2f / %+.2f", g.right_stick_x, g.right_stick_y));
        telemetry.addLine(String.format("LT / RT         : %.2f / %.2f", g.left_trigger, g.right_trigger));
        StringBuilder b = new StringBuilder("Botones: ");
        if (g.a) b.append("A ");
        if (g.b) b.append("B ");
        if (g.x) b.append("X ");
        if (g.y) b.append("Y ");
        if (g.left_bumper) b.append("LB ");
        if (g.right_bumper) b.append("RB ");
        if (g.dpad_up) b.append("D-arr ");
        if (g.dpad_down) b.append("D-ab ");
        if (g.dpad_left) b.append("D-izq ");
        if (g.dpad_right) b.append("D-der ");
        if (g.left_stick_button) b.append("L3 ");
        if (g.right_stick_button) b.append("R3 ");
        if (g.back) b.append("BACK ");
        if (g.start) b.append("START ");
        telemetry.addLine(b.toString());
    }
}
