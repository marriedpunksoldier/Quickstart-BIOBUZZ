package org.firstinspires.ftc.teamcode.subsystems;

/**
 * Counts balls aboard from the mouth sensor (goBILDA 3124-0001-0001 laser
 * distance sensor in digital mode, under the ramp just past the roller): each
 * ball passing it adds one, or takes one away if the roller is running
 * backwards. Two touching balls make one long pulse, told apart by how far the ramp
 * turns during it ({@link #DOUBLE_TURNS}). Shots don't come off automatically yet: call {@link #set} after a
 * volley or a FLOWER pull (4 at once, touching, so the sensor can't split them),
 * and the drivers fix miscounts by hand. No SDK types, so it runs on a plain JVM.
 */
public class BallCounter {

    /** Robots may hold up to 4; repeated 5+ is likely STRATEGIC (TU05). */
    public static final int LIMIT = 4;

    /**
     * Ramp motor turns in one pulse past which it was two touching balls. Robot logs 2026-12-21/24: 47 other
     * pulses ran 0.43-1.84 turns, the one known pair 2.45. TUNE: only one pair measured so far.
     */
    static final double DOUBLE_TURNS = 2.1;

    private int count;
    private boolean seen = false;
    /** Ramp turns since the ball at the sensor arrived, and whether that pulse already counted a second ball. */
    private double pulseTurns = 0;
    private boolean pairCounted = false;

    public BallCounter(int start) {
        count = Math.max(0, start);
        seen = full();   // ball 4 rests at the sensor: it's already counted
    }

    /**
     * Call every loop. {@code ballAtSensor} is the sensor's digital output: its
     * own pot sets the trigger distance, so there's no threshold here.
     */
    public void update(boolean ballAtSensor, boolean reversing) {
        update(ballAtSensor, reversing, 0);
    }

    /** As above, with {@code rampTurns} = ramp motor turns since the last call (+ = up), to split touching balls. */
    public void update(boolean ballAtSensor, boolean reversing, double rampTurns) {
        if (ballAtSensor && !seen) {
            count = Math.max(0, count + (reversing ? -1 : 1));
            pulseTurns = 0;
            pairCounted = false;
        } else if (ballAtSensor) {
            pulseTurns += rampTurns;
            if (!reversing && !pairCounted && pulseTurns >= DOUBLE_TURNS && !full()) {
                count++;
                pairCounted = true;
            }
        }
        seen = ballAtSensor;
    }

    public void set(int n) {
        count = Math.max(0, n);
    }

    public int count() {
        return count;
    }

    public boolean full() {
        return count >= LIMIT;
    }
}
