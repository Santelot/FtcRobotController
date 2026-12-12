package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/*
 * Odometry: goBILDA Pinpoint Odometry Computer + two goBILDA 4-Bar Odometry Pods (confirmed 11 Dec 2026).
 *
 * Hardware configuration (Driver Hub):
 *   Control Hub -> I2C Bus 3 -> "goBILDA Pinpoint Odometry Computer" named "pinpoint"
 *
 * Coordinate system (Pinpoint convention):
 *   +X = robot forward, +Y = robot left, heading CCW positive.
 *
 * BEFORE TRUSTING THE NUMBERS (run "Sensores: Prueba" OpMode):
 *   1. Push the robot forward by hand -> X must INCREASE. If it decreases, flip X_POD_DIRECTION.
 *   2. Slide the robot to its left by hand -> Y must INCREASE. If it decreases, flip Y_POD_DIRECTION.
 *   3. Measure the pod offsets below (they matter when the robot turns).
 */
public class Odometry {

    /*
     * Pod offsets, measured 11 Dec 2026 from the center of rotation (goBILDA convention):
     * X_POD_OFFSET_MM: how far to the SIDE the X-port pod (rolls forward) is. LEFT = +, RIGHT = -.
     * Y_POD_OFFSET_MM: how far FORWARD the Y-port pod (rolls sideways) is.   FRONT = +, BACK = -.
     * Confirmed by the team 11 Dec 2026: X pod 120 mm to the LEFT of center (+),
     * Y pod 165 mm BEHIND center (-).
     * Check: spin the robot in place one full turn. X and Y should come back near 0 (a few mm).
     * If they draw a big circle, a measurement or sign is off.
     */
    public static final double X_POD_OFFSET_MM = 120.0;   // left of center
    public static final double Y_POD_OFFSET_MM = -165.0;  // behind center

    public static final GoBildaPinpointDriver.EncoderDirection X_POD_DIRECTION =
            GoBildaPinpointDriver.EncoderDirection.FORWARD;
    // REVERSED since 11 Dec 2026: blue robot started on F3 facing red, moved to its RIGHT toward F6
    // and the position went toward F1 = moving right was read as moving LEFT (Y counted backwards).
    public static final GoBildaPinpointDriver.EncoderDirection Y_POD_DIRECTION =
            GoBildaPinpointDriver.EncoderDirection.REVERSED;

    public enum Health { READY, CALIBRATING, FAULT, MISSING }

    /*
     * DROPPED READS (FAULT_BAD_READ). Now and then one I2C read from the Pinpoint comes back bad
     * (electrical noise: it happens more when the drive motors pull a lot of current, e.g. fast
     * strafing). The Pinpoint itself keeps tracking at ~1500 Hz; only that one read is lost, and
     * the next good read has the correct position again. So a SHORT bad read is not a fault:
     *   - during it this class returns the LAST GOOD pose (never a corrupt one),
     *   - getHealth() stays READY for up to BAD_READ_GRACE_S, so field-oriented driving and the
     *     autonomous keep working instead of jerking or stopping,
     *   - every fault is still COUNTED and shown on the Driver Hub (getStatusName / faultSummary),
     *     and recentFault() lets the LEDs show it for FAULT_SHOW_S so you can see it happened.
     * A bad read that lasts longer, or any pod-not-detected fault, is a real FAULT immediately.
     * Other FTC teams measured 98% of bad-read episodes clearing within 0.25 s.
     */
    public static final double BAD_READ_GRACE_S = 0.25;
    public static final double FAULT_SHOW_S = 2.0;

    private String status = "NO CONFIGURADO";
    private double faultStartS = -1;           // when the current fault began (-1 = none)
    private double lastFaultS = -1e9;          // when the last fault event began
    private double lastSeriousFaultS = -1e9;   // last pod fault / dropped read longer than the grace
    private String lastFaultName = "";
    private int badReadCount = 0, podFaultCount = 0, otherFaultCount = 0;
    private Pose2D lastGoodPose = new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0);
    private final com.qualcomm.robotcore.util.ElapsedTime clock = new com.qualcomm.robotcore.util.ElapsedTime();

    private final GoBildaPinpointDriver pinpoint;

    public Odometry(HardwareMap hardwareMap) {
        this(hardwareMap, true);
    }

    /**
     * reset = false keeps the Pinpoint's position (hand-off from the autonomous to the TeleOp,
     * see FieldMap). reset = true zeroes it and recalibrates the IMU: robot must be STILL.
     */
    public Odometry(HardwareMap hardwareMap, boolean reset) {
        this(hardwareMap, reset, false);
    }

    /** force = true reads the Pinpoint even with RobotConfig.USE_ODOMETRY off ("Prueba de Odometria"). */
    public Odometry(HardwareMap hardwareMap, boolean reset, boolean force) {
        // 12 Dec: with USE_ODOMETRY = false the Pinpoint is never opened -> MISSING everywhere.
        if (!RobotConfig.USE_ODOMETRY && !force) {
            pinpoint = null;
            return;
        }
        // tryGet returns null instead of crashing if "pinpoint" isn't in the configuration.
        pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, "pinpoint");
        if (pinpoint == null) return;

        pinpoint.setOffsets(X_POD_OFFSET_MM, Y_POD_OFFSET_MM, DistanceUnit.MM);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(X_POD_DIRECTION, Y_POD_DIRECTION);

        // Zero the position and recalibrate the IMU. The robot MUST be still while this happens.
        if (reset) pinpoint.resetPosAndIMU();
    }

    public boolean isConnected() {
        return pinpoint != null;
    }

    /** Call once per loop. Reads the latest position from the Pinpoint and tracks faults. */
    public void update() {
        if (pinpoint == null) return;
        pinpoint.update();
        status = pinpoint.getDeviceStatus().name();
        double now = clock.seconds();
        if (status.startsWith("FAULT")) {
            if (faultStartS < 0) {                 // a new fault event
                faultStartS = now;
                lastFaultS = now;
                lastFaultName = status;
                if (status.equals("FAULT_BAD_READ")) badReadCount++;
                else if (status.contains("POD")) podFaultCount++;
                else otherFaultCount++;
            }
            if (!status.equals("FAULT_BAD_READ") || now - faultStartS > BAD_READ_GRACE_S) lastSeriousFaultS = now;
        } else {
            faultStartS = -1;
            if (status.equals("READY")) lastGoodPose = pinpoint.getPosition();
        }
    }

    /** Raw pod counts (ticks), for "Prueba de Odometria". */
    public int getEncoderX() { return pinpoint == null ? 0 : pinpoint.getEncoderX(); }
    public int getEncoderY() { return pinpoint == null ? 0 : pinpoint.getEncoderY(); }

    /** Zero the position and recalibrate the IMU. Only call while the robot is stopped. */
    public void resetAndCalibrate() {
        if (pinpoint != null) pinpoint.resetPosAndIMU();
        lastGoodPose = new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0);
    }

    /** Tell the Pinpoint where the robot is (e.g. the starting spot on the field). */
    public void setPose(double xInches, double yInches, double headingDegrees) {
        if (pinpoint != null) {
            lastGoodPose = new Pose2D(DistanceUnit.INCH, xInches, yInches,
                    AngleUnit.DEGREES, headingDegrees);
            pinpoint.setPosition(lastGoodPose);
        }
    }

    /** Pose: always the last GOOD reading (a corrupt read is never returned). */
    private Pose2D pose() {
        if (pinpoint == null) return lastGoodPose;
        return status.equals("READY") ? pinpoint.getPosition() : lastGoodPose;
    }

    public double getX(DistanceUnit unit) {
        return pose().getX(unit);
    }

    public double getY(DistanceUnit unit) {
        return pose().getY(unit);
    }

    public double getHeading(AngleUnit unit) {
        return pose().getHeading(unit);
    }

    /** Current Pinpoint status, plus the fault history if there was any (for telemetry). */
    public String getStatusName() {
        if (pinpoint == null) return "NO CONFIGURADO";
        String summary = faultSummary();
        return summary.isEmpty() ? status : status + " | " + summary;
    }

    /** "" if no fault yet; otherwise what the last one was, how long ago, and how many of each. */
    public String faultSummary() {
        int total = badReadCount + podFaultCount + otherFaultCount;
        if (total == 0) return "";
        return String.format("ultima falla: %s hace %.1f s | lecturas malas %d, pods %d, otras %d",
                lastFaultName, clock.seconds() - lastFaultS, badReadCount, podFaultCount, otherFaultCount);
    }

    /** True if a fault that can cost position (pods, long bad read) happened in the last FAULT_SHOW_S. */
    public boolean recentSeriousFault() {
        return clock.seconds() - lastSeriousFaultS < FAULT_SHOW_S;
    }

    /** True if any fault (even a short handled bad read) started in the last FAULT_SHOW_S. */
    public boolean recentFault() {
        return clock.seconds() - lastFaultS < FAULT_SHOW_S;
    }

    public Health getHealth() {
        if (pinpoint == null) return Health.MISSING;
        if (status.equals("READY")) return Health.READY;
        if (status.equals("FAULT_BAD_READ") && faultStartS >= 0
                && clock.seconds() - faultStartS < BAD_READ_GRACE_S) {
            return Health.READY; // short dropped read: last good pose is in use, keep going
        }
        if (status.startsWith("FAULT")) return Health.FAULT;
        return Health.CALIBRATING; // NOT_READY or CALIBRATING
    }
}
