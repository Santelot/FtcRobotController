package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.ElapsedTime;

import static org.firstinspires.ftc.teamcode.RobotConfig.*;

/*
 * ArmControl: the flower RAMP (arm_servo_1 + arm_servo_2) in three positions.
 *
 *   ZERO ... start of the match (raised). Set at INIT. Never reached again with the D-pad.
 *   P1 ..... resting position DURING the match. Every program goes here at PLAY.
 *   P2 ..... lowered (clears the HuskyLens's view).
 *   D-pad DOWN: one step down (ZERO -> P1 -> P2).  D-pad UP: P2 -> P1 only.
 *
 * Positions are SERVO ANGLES (what "Calibracion de Servos" shows), one per servo, in RobotConfig.
 * Both servos start and arrive at the same moment: each gets a speed in proportion to its own
 * travel, the longer one at ARM_SPEED_DEG_S.
 */
public class ArmControl {

    public enum Position { ZERO, P1, P2 }

    private final DegreeServo s1, s2;
    private Position position = Position.ZERO;
    private final ElapsedTime timer = new ElapsedTime();

    /** Both servos must exist (use only with a complete pair). */
    public ArmControl(DegreeServo s1, DegreeServo s2) {
        this.s1 = s1;
        this.s2 = s2;
    }

    public void holdZero() {
        s1.holdZero();
        s2.holdZero();
        position = Position.ZERO;
        timer.reset();
    }

    public void goTo(Position p) {
        double t1 = target(s1, p, ARM_1_P1_SERVO_DEG, ARM_1_P2_SERVO_DEG);
        double t2 = target(s2, p, ARM_2_P1_SERVO_DEG, ARM_2_P2_SERVO_DEG);
        double d1 = Math.abs(t1 - s1.getCurrent()), d2 = Math.abs(t2 - s2.getCurrent());
        double longest = Math.max(d1, d2);
        if (longest > 0.01) {
            s1.setSpeed(ARM_SPEED_DEG_S * d1 / longest);
            s2.setSpeed(ARM_SPEED_DEG_S * d2 / longest);
        }
        s1.setTarget(t1);
        s2.setTarget(t2);
        position = p;
    }

    /** D-pad DOWN. */
    public void stepDown() {
        if (position == Position.ZERO) goTo(Position.P1);
        else if (position == Position.P1) goTo(Position.P2);
    }

    /** D-pad UP: back to P1, never to ZERO during a match. */
    public void stepUp() {
        if (position == Position.P2) goTo(Position.P1);
    }

    public Position getPosition() {
        return position;
    }

    public boolean arrived() {
        return s1.atTarget() && s2.atTarget();
    }

    public void update(double dt) {
        s1.update(dt);
        s2.update(dt);
        timer.reset();
    }

    /** For programs without their own loop timer. */
    public void update() {
        update(Math.min(timer.seconds(), 0.1));
    }

    /** e.g. "P1 (150 / 270 grados)" */
    public String describe() {
        return String.format("%s (%.0f / %.0f grados)%s", position,
                s1.getServoAngleDeg(), s2.getServoAngleDeg(), arrived() ? "" : " moviendo");
    }

    private static double target(DegreeServo s, Position p, double p1ServoDeg, double p2ServoDeg) {
        if (p == Position.P1) return s.degForServoAngle(p1ServoDeg);
        if (p == Position.P2) return s.degForServoAngle(p2ServoDeg);
        return 0;
    }
}
