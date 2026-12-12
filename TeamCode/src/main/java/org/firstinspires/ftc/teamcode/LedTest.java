package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import static org.firstinspires.ftc.teamcode.RobotConfig.*;

/*
 * "Prueba de LEDs" - GO EASY lighting test. Nothing on the robot moves.
 *
 *   D-pad LEFT / RIGHT .. previous / next state (every effect of StatusLights, in priority order)
 *   D-pad UP / DOWN ..... brightness +10 / -10 % (this session only; set LED_BRIGHTNESS to keep it)
 *   RB / LB ............. animation speed x1.25 / /1.25 (this session only; tune the constants in
 *                         StatusLights to keep it)
 *   A ................... re-send the current state
 *
 * Use it to check: the Afterglow FLOWS magenta <-> orange along the LEDs (never the whole strip at
 * once); whole-robot flows run from LED 1 toward LED 36 (else flip StatusLights.INCREASING_INDEX);
 * intake (Neon Cruise inward) runs 1->18 on the left and 36->19 on the right; colors are clearly
 * different from each other; the reported strip length is 36.
 */
@TeleOp(name = "Prueba de LEDs", group = "Diagnostico")
public class LedTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        StatusLights lights = new StatusLights(hardwareMap);
        StatusLights.RobotState[] states = StatusLights.RobotState.values();
        int index = StatusLights.RobotState.IDLE.ordinal();
        lights.show(states[index]);
        boolean lastL = false, lastR = false, lastU = false, lastD = false, lastA = false, lastRb = false, lastLb = false;

        while (!isStopRequested()) {
            if (gamepad1.dpad_right && !lastR) { index = (index + 1) % states.length; lights.show(states[index]); }
            if (gamepad1.dpad_left && !lastL) { index = (index + states.length - 1) % states.length; lights.show(states[index]); }
            if (gamepad1.dpad_up && !lastU) { lights.setBrightness(lights.getBrightness() + 10); lights.refresh(); }
            if (gamepad1.dpad_down && !lastD) { lights.setBrightness(lights.getBrightness() - 10); lights.refresh(); }
            if (gamepad1.right_bumper && !lastRb) { lights.setSpeedScale(lights.getSpeedScale() * 1.25f); lights.refresh(); }
            if (gamepad1.left_bumper && !lastLb) { lights.setSpeedScale(lights.getSpeedScale() / 1.25f); lights.refresh(); }
            if (gamepad1.a && !lastA) lights.refresh();
            lastL = gamepad1.dpad_left; lastR = gamepad1.dpad_right; lastU = gamepad1.dpad_up;
            lastD = gamepad1.dpad_down; lastA = gamepad1.a; lastRb = gamepad1.right_bumper; lastLb = gamepad1.left_bumper;

            telemetry.addLine("PRUEBA DE LEDs (GO EASY) - funciona en INIT y en PLAY, nada se mueve");
            telemetry.addLine("D-pad izq/der: estado | arr/ab: brillo | RB/LB: velocidad | A: reenviar");
            telemetry.addData("Estado", "%d/%d %s", index + 1, states.length, states[index]);
            telemetry.addData("Se ve", StatusLights.describe(states[index]));
            telemetry.addData("Mostrando de verdad", lights.getState() == states[index] ? "si"
                    : "NO (error de I2C o LEDS_ENABLED = false)");
            telemetry.addData("Brillo", "%d %%%s", lights.getBrightness(), LED_MATCH_SAFE ? " (modo seguro: max 50)" : "");
            telemetry.addData("Velocidad", "x%.2f", lights.getSpeedScale());
            telemetry.addData("LEDs en la tira", "%d (cambiar con LED_STRIP_LENGTH si no es el real)", lights.getLedCount());
            telemetry.addData("Prism", lights.diagnostics());
            telemetry.update();
            sleep(50);
        }
    }
}
