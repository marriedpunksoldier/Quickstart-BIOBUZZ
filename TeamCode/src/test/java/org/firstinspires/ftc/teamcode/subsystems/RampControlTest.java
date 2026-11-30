package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class RampControlTest {
    private static final double EPS = 1e-9;

    @Test
    public void runsWhenFullAndIntaking() {
        assertEquals(1.0, RampControl.power(true, false, false), EPS);
    }

    @Test
    public void feedWinsOverOut() {
        assertEquals(1.0, RampControl.power(true, true, true), EPS);
        assertTrue(RampControl.gateOpen(true));
    }

    @Test
    public void idleHolds() {
        assertEquals(0, RampControl.power(false, false, false), EPS);
        assertFalse(RampControl.gateOpen(false));
    }

    @Test
    public void outReverses() {
        assertEquals(-1.0, RampControl.power(false, true, false), EPS);
    }

    private static final double DELAY = RampControl.KICK_DELAY_SEC;
    private static final double PULSE = RampControl.KICK_PULSE_SEC;

    @Test
    public void kickerIsDownForTheFirstKickDelayOfAFeed() {
        assertFalse(RampControl.kickerUp(true, 0));
        assertFalse(RampControl.kickerUp(true, DELAY / 2));
        assertFalse(RampControl.kickerUp(true, DELAY - 0.001));
    }

    @Test
    public void kickerIsUpDuringThePulse() {
        assertTrue(RampControl.kickerUp(true, DELAY));
        assertTrue(RampControl.kickerUp(true, DELAY + PULSE / 2));
        assertTrue(RampControl.kickerUp(true, DELAY + PULSE - 0.001));
    }

    @Test
    public void kickerIsDownAfterThePulseWhileFeedIsStillHeld() {
        assertFalse(RampControl.kickerUp(true, DELAY + PULSE));
        assertFalse(RampControl.kickerUp(true, DELAY + PULSE + 10));
    }

    @Test
    public void kickerIsDownWhenFeedIsReleased() {
        assertFalse(RampControl.kickerUp(false, DELAY + PULSE / 2));
        assertFalse(RampControl.kickerUp(false, 0));
    }

    @Test
    public void volleyCountsAsDoneOnlyAfterTheWholeSequence() {
        assertFalse(RampControl.volleyDone(DELAY + PULSE - 0.001));
        assertTrue(RampControl.volleyDone(DELAY + PULSE));
    }
}
