package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;

import static org.firstinspires.ftc.teamcode.RobotConfig.*;

/*
 * RobotServos - builds every servo of the new robot from RobotConfig, the same way in every
 * program. Each returns null if that servo is not in the configuration.
 *
 * PAIRS (arm, turret): both servos of a pair get the same mechanism target, the same speed and,
 * through DegreeServo.linkLimits(), the same limits. Always build a pair with pair().
 */
public final class RobotServos {

    private RobotServos() {}

    /** Both arm servos, limits linked. Index 0 = arm_servo_1, 1 = arm_servo_2 (may be null). */
    public static DegreeServo[] armPair(HardwareMap hw) {
        DegreeServo a = DegreeServo.create(hw, ARM_SERVO_1, DegreeServo.STANDARD_RANGE_DEG, ARM_1_ZERO_DEG,
                ARM_1_DIRECTION, ARM_1_SCALE, ARM_MIN_DEG, ARM_MAX_DEG, ARM_SPEED_DEG_S);
        int dir2 = ARM_SERVOS_MIRRORED ? -ARM_1_DIRECTION : ARM_1_DIRECTION;
        DegreeServo b = DegreeServo.create(hw, ARM_SERVO_2, DegreeServo.STANDARD_RANGE_DEG, ARM_2_ZERO_DEG,
                dir2, ARM_2_SCALE, ARM_MIN_DEG, ARM_MAX_DEG, ARM_SPEED_DEG_S);
        DegreeServo.linkLimits(a, b);
        return new DegreeServo[]{a, b};
    }

    /**
     * Both turret servos. They drive ONE shared gear, so they ALWAYS turn the SAME direction, with
     * the same target, speed and limits. There is deliberately no setting that can make them
     * turn opposite ways.
     */
    public static DegreeServo[] turretPair(HardwareMap hw) {
        double[] l1 = turretLimits(TURRET_1_ZERO_DEG), l2 = turretLimits(TURRET_2_ZERO_DEG);
        DegreeServo a = DegreeServo.create(hw, TURRET_SERVO_1, DegreeServo.STANDARD_RANGE_DEG, TURRET_1_ZERO_DEG,
                TURRET_DIRECTION, 1.0, l1[0], l1[1], TURRET_SPEED_DEG_S);
        DegreeServo b = DegreeServo.create(hw, TURRET_SERVO_2, DegreeServo.STANDARD_RANGE_DEG, TURRET_2_ZERO_DEG,
                TURRET_DIRECTION, 1.0, l2[0], l2[1], TURRET_SPEED_DEG_S);
        DegreeServo.linkLimits(a, b);
        return new DegreeServo[]{a, b};
    }

    /** Turret limits in mechanism degrees {min, max} from the cable limits in servo degrees. */
    public static double[] turretLimits(double zeroServoDeg) {
        double x = (TURRET_MIN_SERVO_DEG - zeroServoDeg) / TURRET_DIRECTION;
        double y = (TURRET_MAX_SERVO_DEG - zeroServoDeg) / TURRET_DIRECTION;
        return new double[]{Math.min(x, y), Math.max(x, y)};
    }

    /** 5-turn servo. Limits 0..90 deg counterclockwise: never clockwise past ZERO. */
    public static DegreeServo hood(HardwareMap hw) {
        return DegreeServo.create(hw, HOOD_SERVO, HOOD_RANGE_DEG, HOOD_ZERO_DEG, HOOD_DIRECTION, 1.0,
                HOOD_MIN_DEG, HOOD_MAX_DEG, HOOD_SPEED_DEG_S);
    }
}
