package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** Run: ./gradlew :TeamCode:testDebugUnitTest */
public class BallCounterTest {

    private static void pass(BallCounter b, boolean reversing) {
        b.update(true, reversing);
        b.update(false, reversing);
    }

    @Test
    public void eachBallCountsOnceToFull() {
        BallCounter b = new BallCounter(0);
        for (int i = 0; i < BallCounter.LIMIT; i++) {
            assertFalse(b.full());
            b.update(true, false);
            b.update(true, false);   // still in front: no double count
            b.update(false, false);
        }
        assertEquals(BallCounter.LIMIT, b.count());
        assertTrue(b.full());
    }

    @Test
    public void reversingCountsDownAndNeverBelowZero() {
        BallCounter b = new BallCounter(1);
        pass(b, true);
        pass(b, true);
        assertEquals(0, b.count());
    }

    /** One pulse at the sensor while the ramp turns {@code turns}, in loops of 0.3 turns or less. */
    private static void pulse(BallCounter b, double turns, boolean reversing) {
        b.update(true, reversing, 0.3);   // turned before the ball got there: must not count towards the pulse
        for (double t = 0; t < turns; t += 0.3) b.update(true, reversing, Math.min(0.3, turns - t));
        b.update(false, reversing, 0);
    }

    @Test
    public void touchingPairCountsAsTwo() {
        BallCounter b = new BallCounter(1);
        pulse(b, 2.45, false);            // robot log 2026-12-24 14:25: two balls, counted as one
        assertEquals(3, b.count());
        pulse(b, 1.84, false);            // the longest single ball in the 15 logs
        assertEquals(4, b.count());
    }

    @Test
    public void longPulseAddsOnlyOneExtraAndNeverPastFull() {
        BallCounter b = new BallCounter(0);
        pulse(b, 9, false);               // a ball stuck at the sensor
        assertEquals(2, b.count());
        b.set(BallCounter.LIMIT - 1);
        pulse(b, 2.45, false);
        assertEquals(BallCounter.LIMIT, b.count());
    }

    @Test
    public void longPulseWhileReversingTakesOffOne() {
        BallCounter b = new BallCounter(3);
        pulse(b, -2.45, true);
        assertEquals(2, b.count());
    }

    @Test
    public void setOverrides() {
        BallCounter b = new BallCounter(BallCounter.LIMIT);
        b.set(0);
        assertEquals(0, b.count());
        b.set(-3);
        assertEquals(0, b.count());
    }

    @Test
    public void aPreloadedBallFourAtTheSensorIsNotCountedAgain() {
        BallCounter c = new BallCounter(BallCounter.LIMIT);
        c.update(true, false);
        assertEquals(BallCounter.LIMIT, c.count());
    }
}
