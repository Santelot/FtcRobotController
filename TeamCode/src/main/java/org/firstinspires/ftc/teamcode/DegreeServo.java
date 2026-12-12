package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

/*
 * DegreeServo - drives one goBILDA 2000 Series servo (standard mode) in DEGREES.
 *
 *   0 deg     = the mechanism's start pose (the servo angle given as "zero").
 *   POSITION  - setTarget(deg) / nudge(deg). Every target is clipped to [minDeg, maxDeg], so the
 *               servo can never be told to go past its soft stops.
 *   STRENGTH  - setSpeed(deg/s): how fast it may travel toward the target. release(): go limp.
 *               (The servo's torque itself cannot be changed by code.)
 *
 * Call update(dt) every loop: that is what actually moves the servo, at the set speed.
 *
 * Hardware facts (goBILDA 2000 Series spec): 500-2500 us covers the whole travel, clockwise as the
 * signal increases. Standard servos: 300 deg (0.15 deg/us). 5-turn servos: 1800 deg (0.90 deg/us).
 * Pass the servo's travel as rangeDeg. The constructor widens the hub's PWM range to 500-2500 us.
 *
 * Limits: the constructor also shrinks [minDeg, maxDeg] to what the servo can physically reach
 * from its ZERO. For a pair that drives one part, linkLimits() gives both the SAME limits, so one
 * servo can never stop at its end while the other keeps going.
 */
public class DegreeServo {

    public static final double STANDARD_RANGE_DEG = 300.0;  // goBILDA 2000 Series
    public static final double FIVE_TURN_RANGE_DEG = 1800.0; // goBILDA 2000 Series 5-Turn
    public static final double PWM_MIN_US = 500.0;
    public static final double PWM_MAX_US = 2500.0;

    private final Servo servo;
    private final String name;
    private final double rangeDeg;    // full travel: 300 or 1800
    private final double degPerUs;    // 0.15 or 0.90
    private final double zeroDeg;     // servo angle (0..rangeDeg) of the start pose
    private final int direction;      // +1 clockwise, -1 counterclockwise
    private final double scale;       // servo degrees per mechanism degree (trim)
    private double minDeg, maxDeg;
    private double pwmMinUs = 600, pwmMaxUs = 2400; // SDK default until widened below

    private double speedDegPerS;
    private double targetDeg = 0;
    private double currentDeg = 0;
    private boolean powered = false;

    /** Returns null (instead of crashing) if the servo is not in the configuration. */
    public static DegreeServo create(HardwareMap hw, String name, double rangeDeg, double zeroDeg,
                                     int direction, double scale, double minDeg, double maxDeg,
                                     double speedDegPerS) {
        Servo s = hw.tryGet(Servo.class, name);
        return s == null ? null
                : new DegreeServo(s, name, rangeDeg, zeroDeg, direction, scale, minDeg, maxDeg, speedDegPerS);
    }

    public DegreeServo(Servo servo, String name, double rangeDeg, double zeroDeg, int direction,
                       double scale, double minDeg, double maxDeg, double speedDegPerS) {
        this.servo = servo;
        this.name = name;
        this.rangeDeg = rangeDeg;
        this.degPerUs = rangeDeg / (PWM_MAX_US - PWM_MIN_US);
        this.zeroDeg = Range.clip(zeroDeg, 0, rangeDeg);
        this.direction = direction >= 0 ? 1 : -1;
        this.scale = scale;
        this.speedDegPerS = speedDegPerS;

        // Soft limits, shrunk to what the servo can physically reach from ZERO.
        double k = this.direction * scale;
        double reachA = (0 - this.zeroDeg) / k, reachB = (rangeDeg - this.zeroDeg) / k;
        this.minDeg = Math.max(Math.min(minDeg, maxDeg), Math.min(reachA, reachB));
        this.maxDeg = Math.min(Math.max(minDeg, maxDeg), Math.max(reachA, reachB));

        if (servo instanceof PwmControl) {
            ((PwmControl) servo).setPwmRange(new PwmControl.PwmRange(PWM_MIN_US, PWM_MAX_US));
            pwmMinUs = PWM_MIN_US;
            pwmMaxUs = PWM_MAX_US;
        }
    }

    // ------------------------------- POSITION -------------------------------

    /** Where the mechanism should go, in degrees from the start pose. Clipped to the limits. */
    public void setTarget(double deg) {
        targetDeg = Range.clip(deg, minDeg, maxDeg);
    }

    /** Move the target by this many degrees (still clipped to the limits). */
    public void nudge(double deg) {
        setTarget(targetDeg + deg);
    }

    public double getTarget() { return targetDeg; }

    /** Where the servo has been commanded to so far (follows the target at the set speed). */
    public double getCurrent() { return currentDeg; }

    public boolean atTarget() { return Math.abs(targetDeg - currentDeg) < 0.01; }

    public double getMinDeg() { return minDeg; }

    public double getMaxDeg() { return maxDeg; }

    /**
     * For two servos that drive the SAME part: both get the limits they share, so the pair always
     * moves together and stops together.
     */
    public static void linkLimits(DegreeServo a, DegreeServo b) {
        if (a == null || b == null) return;
        double min = Math.max(a.minDeg, b.minDeg);
        double max = Math.min(a.maxDeg, b.maxDeg);
        a.minDeg = min; b.minDeg = min;
        a.maxDeg = max; b.maxDeg = max;
    }

    // ------------------------------- STRENGTH -------------------------------

    /** How fast the servo may travel, in degrees per second. */
    public void setSpeed(double degPerS) { speedDegPerS = Math.max(0, degPerS); }

    public double getSpeed() { return speedDegPerS; }

    /** Cut the signal: the servo goes limp and stops holding. update() powers it again. */
    public void release() {
        powered = false;
        if (servo instanceof PwmControl) ((PwmControl) servo).setPwmDisable();
    }

    public boolean isPowered() { return powered; }

    // ------------------------------- RUN -------------------------------

    /**
     * First command: power the servo and hold the start pose (0 deg). This jump cannot be slowed,
     * which is why ZERO must match the real start pose.
     */
    public void holdZero() {
        targetDeg = Range.clip(0, minDeg, maxDeg);
        currentDeg = targetDeg;
        write();
    }

    /** Call every loop. Moves the command toward the target at no more than the set speed. */
    public void update(double dt) {
        double step = speedDegPerS * Math.max(0, dt);
        double error = targetDeg - currentDeg;
        currentDeg = Math.abs(error) <= step ? targetDeg : currentDeg + Math.signum(error) * step;
        write();
    }

    /** Servo angle (0..range) currently commanded, for telemetry/calibration. */
    public double getServoAngleDeg() {
        return Range.clip(zeroDeg + direction * scale * currentDeg, 0, rangeDeg);
    }

    public double getRangeDeg() { return rangeDeg; }

    /** Mechanism degrees (from the start pose) that put the servo at this servo angle. */
    public double degForServoAngle(double servoAngleDeg) {
        return (servoAngleDeg - zeroDeg) / (direction * scale);
    }

    public String getName() { return name; }

    private void write() {
        if (!powered) {
            if (servo instanceof PwmControl) ((PwmControl) servo).setPwmEnable();
            powered = true;
        }
        servo.setPosition(toPosition(getServoAngleDeg()));
    }

    /** Servo angle (0..range deg) to the SDK's 0-1 position for the hub's current PWM range. */
    private double toPosition(double servoAngleDeg) {
        double us = PWM_MIN_US + servoAngleDeg / degPerUs;
        return Range.clip((us - pwmMinUs) / (pwmMaxUs - pwmMinUs), 0.0, 1.0);
    }
}
