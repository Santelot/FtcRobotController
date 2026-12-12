package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import static org.firstinspires.ftc.teamcode.RobotConfig.*;

/*
 * ShooterController - holds the flywheel at a TARGET SPEED (encoder ticks per second) instead of a
 * fixed power, so shots stay the same when the battery sags, the motor warms up or friction
 * changes (11 Dec 2026: shots went low with "the same power").
 *
 * Every loop:  power = feed-forward + P x error + I (slow correction)
 *   feed-forward = SHOOTER_KF x speed x (12 V / battery volts)   <- battery compensation
 *   P            = SHOOTER_KP x (target - measured)              <- pushes harder after each shot
 *   I            = slowly learns whatever the feed-forward misses (friction, wear)
 * The target itself ramps up at SHOOTER_ACCEL_TPS2 (gentle spin-up, no current spike).
 * READY = measured speed within SHOOTER_READY_TOL_TPS of the target for SHOOTER_READY_HOLD_S.
 * After each shot the wheel slows: not ready until it is back, so every pollen leaves at the same
 * speed. Target 0 = power 0, the flywheel coasts (FLOAT).
 *
 * Units: ticks/s as the motor encoder reports them. Any goBILDA 5202/3/4 motor does ~2,800 ticks/s
 * at 12 V with no load (encoder on the motor shaft, 28 counts per motor turn), whatever the gearbox.
 * If the encoder gives nothing (cable unplugged) the controller says so and runs on feed-forward
 * only, "ready" by time.
 */
public class ShooterController {

    private final DcMotorEx motor;
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private final ElapsedTime inTolerance = new ElapsedTime();
    private final ElapsedTime spinning = new ElapsedTime();
    private double volts = 12.0;
    private double setpoint = 0, target = 0, velocity = 0, power = 0, integral = 0;
    private boolean wasInTolerance = false, encoderMissing = false;

    private final java.util.List<VoltageSensor> sensors;

    public ShooterController(DcMotorEx motor, HardwareMap hw) {
        this.motor = motor;
        java.util.List<VoltageSensor> s;
        try {
            s = hw.getAll(VoltageSensor.class);
        } catch (RuntimeException e) {
            s = null;
        }
        sensors = s == null ? new java.util.ArrayList<VoltageSensor>() : s;
        readVoltage();
    }

    /** Call every loop. targetTps = 0 turns the shooter off. */
    public void update(double targetTps, double dt) {
        if (voltageTimer.seconds() > 0.25) readVoltage();   // voltage read is slow: 4 times a second
        target = Math.max(0, targetTps);

        // gentle spin-up; coming down is immediate (the wheel just coasts)
        if (target > setpoint) setpoint = Math.min(target, setpoint + SHOOTER_ACCEL_TPS2 * dt);
        else setpoint = target;

        double v = Math.abs(motor.getVelocity());
        velocity += SHOOTER_VELOCITY_FILTER * (v - velocity);

        if (target <= 0) {
            power = 0;
            integral = 0;
            spinning.reset();
            wasInTolerance = false;
            motor.setPower(0);
            return;
        }

        // 12 Dec (match logs): the old "no encoder" check fired on a JAMMED wheel (100% power, 0 speed,
        // battery sagging) and then left the shooter blind (feed-forward only, ~940 of 1150) for the
        // rest of the match. Disabled. Instead: a stall = full power + no movement for 0.35 s ->
        // UNJAM: wheel off for UNJAM_S while the caller pulls the pollen back, then a fresh spin-up.
        // if (!encoderMissing && spinning.seconds() > 1.5 && setpoint > 500 && velocity < 50) encoderMissing = true;
        if (unjamming) {
            if (unjamTimer.seconds() < UNJAM_S) {
                power = 0; setpoint = 0; integral = 0; wasInTolerance = false;
                motor.setPower(0);
                return;
            }
            unjamming = false;
            spinning.reset();
        }
        if (v < 50 && power > 0.8) {
            if (!stalling) { stalling = true; stallTimer.reset(); }
            if (stallTimer.seconds() > STALL_S) {
                unjamming = true; stalling = false; jams++;
                unjamTimer.reset();
                power = 0; setpoint = 0; integral = 0; wasInTolerance = false;
                motor.setPower(0);
                return;
            }
        } else {
            stalling = false;
        }

        double ff = SHOOTER_KF * setpoint * (NOMINAL_VOLTS / Math.max(volts, 8.0));
        if (encoderMissing) {
            power = Range.clip(ff, 0, 1);
        } else {
            double error = setpoint - velocity;
            if (Math.abs(error) < SHOOTER_I_ZONE_TPS) {          // learn only near the target (no windup)
                integral = Range.clip(integral + SHOOTER_KI * error * dt, -SHOOTER_I_MAX, SHOOTER_I_MAX);
            }
            power = Range.clip(ff + SHOOTER_KP * error + integral, 0, 1);
        }
        motor.setPower(power);

        boolean ok = setpoint >= target && Math.abs(target - velocity) <= SHOOTER_READY_TOL_TPS;
        if (ok && !wasInTolerance) inTolerance.reset();
        wasInTolerance = ok;
    }

    public static final double STALL_S = 0.35, UNJAM_S = 0.5;
    private final ElapsedTime stallTimer = new ElapsedTime(), unjamTimer = new ElapsedTime();
    private boolean stalling = false, unjamming = false;
    private int jams = 0;

    /** True while the wheel is off after a jam: the caller should pull the pollen BACK (reverse feed). */
    public boolean unjamming() { return unjamming; }
    public int jams() { return jams; }

    /** At the target speed (steady). Without encoder: target reached + 1 s. */
    public boolean ready() {
        if (unjamming || target <= 0 || setpoint < target) return false;
        if (encoderMissing) return spinning.seconds() > target / SHOOTER_ACCEL_TPS2 + 1.0;
        return wasInTolerance && inTolerance.seconds() >= SHOOTER_READY_HOLD_S;
    }

    public boolean isOn() { return target > 0; }
    public double getTarget() { return target; }
    public double getVelocity() { return velocity; }
    public double getPower() { return power; }
    public double getVolts() { return volts; }
    public boolean encoderMissing() { return encoderMissing; }

    /** Approximate motor-shaft RPM, for reference only. */
    public static double rpm(double tps) {
        return tps * 60.0 / SHOOTER_TICKS_PER_MOTOR_REV;
    }

    /** One line for telemetry. */
    public String describe() {
        return String.format("objetivo %.0f | real %.0f ticks/s (%+.0f) | pot %.2f | %.1f V%s",
                target, velocity, velocity - target, power, volts,
                encoderMissing ? " | SIN ENCODER: solo feed-forward" : "");
    }

    private void readVoltage() {
        voltageTimer.reset();
        double best = 0;
        for (VoltageSensor s : sensors) {
            try {
                double v = s.getVoltage();
                if (v > 1 && (best == 0 || v < best)) best = v; // the lowest real reading = the battery under load
            } catch (RuntimeException ignored) {
            }
        }
        if (best > 0) volts = best;
    }
}
