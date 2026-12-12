package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import static org.firstinspires.ftc.teamcode.RobotConfig.*;

/*
 * IndexerBackoff: when the shoot trigger is PRESSED, intake + indexer first turn OUTWARD (the same
 * way as X) until the indexer has turned INDEXER_BACKOFF_TURNS, so no pollen touches the shooter
 * while it spins up. Feeding waits until done(). Releasing the trigger re-arms it.
 * The pair stays bound: the TeleOp gives both the same power (INDEXER_BACKOFF_POWER, reversed).
 * Measured with the indexer's encoder; if it doesn't move (unplugged), it ends after a timeout.
 */
public class IndexerBackoff {

    private final DcMotorEx indexer;
    private boolean active = false, done = false, lastShoot = false;
    private int start = 0;
    private final ElapsedTime timer = new ElapsedTime();

    public IndexerBackoff(DcMotorEx indexer) {
        this.indexer = indexer;
    }

    /** Call every loop with the shoot button state. */
    public void update(boolean shootHeld) {
        if (shootHeld && !lastShoot) {          // trigger just pressed
            active = true;
            done = false;
            start = indexer.getCurrentPosition();
            timer.reset();
        }
        if (!shootHeld) {
            active = false;
            done = false;
        }
        lastShoot = shootHeld;
        if (active && (turned() >= INDEXER_BACKOFF_TURNS || timer.seconds() > INDEXER_BACKOFF_TIMEOUT_S)) {
            active = false;
            done = true;
        }
    }

    /** True while the pair must turn outward. */
    public boolean active() {
        return active;
    }

    /** True once the back-off for this trigger press is finished (feeding allowed). */
    public boolean done() {
        return done;
    }

    /** Indexer turns since the trigger was pressed (output shaft). */
    public double turned() {
        return Math.abs(indexer.getCurrentPosition() - start) / INDEXER_TICKS_PER_REV;
    }
}
