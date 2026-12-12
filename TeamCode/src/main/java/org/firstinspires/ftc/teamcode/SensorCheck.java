package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/*
 * Sensores: Prueba
 * Checks the Pinpoint, HuskyLens and Prism LEDs WITHOUT moving any motor.
 *
 *   - Push the robot by hand: forward -> X goes up, to its left -> Y goes up,
 *     turn it left (counter-clockwise) -> heading goes up.
 *   - Point the HuskyLens at an AprilTag to see its learned ID and position.
 *   - D-pad right / left: cycle through every LED state to check the colors.
 *   - A: zero the odometry and recalibrate (robot must be still).
 */
@TeleOp(name = "Sensores: Prueba", group = "StarterBot")
public class SensorCheck extends OpMode {

    private Odometry odometry;
    private TagVision vision;
    private StatusLights lights;

    private int ledIndex = StatusLights.RobotState.IDLE.ordinal();
    private boolean lastRight = false;
    private boolean lastLeft = false;
    private boolean lastA = false;

    @Override
    public void init() {
        odometry = new Odometry(hardwareMap);
        vision = new TagVision(hardwareMap);
        lights = new StatusLights(hardwareMap);
        lights.show(StatusLights.RobotState.CALIBRATING);
    }

    @Override
    public void init_loop() {
        odometry.update();
        report();
    }

    @Override
    public void loop() {
        odometry.update();
        vision.update();

        StatusLights.RobotState[] states = StatusLights.RobotState.values();
        if (gamepad1.dpad_right && !lastRight) ledIndex = (ledIndex + 1) % states.length;
        if (gamepad1.dpad_left && !lastLeft) ledIndex = (ledIndex - 1 + states.length) % states.length;
        lastRight = gamepad1.dpad_right;
        lastLeft = gamepad1.dpad_left;
        lights.show(states[ledIndex]);

        if (gamepad1.a && !lastA) odometry.resetAndCalibrate();
        lastA = gamepad1.a;

        report();
    }

    private void report() {
        telemetry.addLine("== PINPOINT (I2C 3) ==");
        telemetry.addData("Estado", odometry.getStatusName());
        telemetry.addData("X (in)", "%.2f", odometry.getX(DistanceUnit.INCH));
        telemetry.addData("Y (in)", "%.2f", odometry.getY(DistanceUnit.INCH));
        telemetry.addData("Heading (deg)", "%.1f", odometry.getHeading(AngleUnit.DEGREES));
        telemetry.addLine("Adelante -> X sube | Izquierda -> Y sube | Girar izq -> heading sube");

        telemetry.addLine("== HUSKYLENS (I2C 2) ==");
        if (!vision.isConnected()) {
            telemetry.addLine("NO RESPONDE: revisa cable y configuracion 'huskylens'");
        } else {
            telemetry.addData("Tags vistos", vision.getTagsSeen());
            telemetry.addData("Objetivo", vision.hasTarget()
                    ? String.format("ID %d | error %d px | ancho %d px", vision.getTargetId(),
                            vision.getErrorPx(), vision.getWidthPx())
                    : "ninguno");
        }

        telemetry.addLine("== PRISM LEDs (I2C 1) ==");
        telemetry.addData("Conectado", lights.isConnected() ? "SI" : "NO: revisa configuracion 'prism'");
        telemetry.addData("Mostrando", StatusLights.describe(lights.getState()));
        telemetry.addLine("D-pad izq/der: cambiar color | A: reiniciar odometria");
    }
}
