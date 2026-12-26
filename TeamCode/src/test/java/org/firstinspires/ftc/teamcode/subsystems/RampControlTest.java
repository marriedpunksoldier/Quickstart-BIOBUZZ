package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class RampControlTest {
    private static final double EPS = 1e-9;

    @Test
    public void stopsOnceFullAndSeatedButStillFeedsAndSpits() {
        assertEquals(1.0, RampControl.power(true, false, false, false), EPS);
        assertEquals(0, RampControl.power(true, false, false, true), EPS);
        assertEquals(1.0, RampControl.power(true, false, true, true), EPS);
        assertEquals(-1.0, RampControl.power(true, true, false, true), EPS);
    }

    @Test
    public void gateOpensOnlyToFeedOrSpitOut() {
        assertFalse(RampControl.gateOpen(false, false));
        assertTrue(RampControl.gateOpen(true, false));
        assertTrue(RampControl.gateOpen(false, true));
    }

    @Test
    public void rampRunsUntilBallsOneToThreeAreSeatedThenWaitsForTheNext() {
        for (int balls = 1; balls < BallCounter.LIMIT; balls++) {
            double t = RampControl.seatClock(9, 0.02, true, false, balls, 1);    // ball at the sensor: start again
            assertFalse(RampControl.seated(t, balls));
            t = RampControl.seatClock(t, RampControl.SEAT_SEC[balls] - 0.01, false, false, balls, 1);
            assertFalse(RampControl.seated(t, balls));
            t = RampControl.seatClock(t, 0.02, false, false, balls, 1);
            assertTrue(RampControl.seated(t, balls));
            assertTrue(RampControl.seated(RampControl.seatClock(t, 5.0, false, false, balls, 0), balls));
        }
    }

    @Test
    public void rampStopsAfterBallFourArrivesEvenThoughItStaysAtTheSensor() {
        int full = BallCounter.LIMIT;
        double t = RampControl.seatClock(9, 0.02, true, true, full, 1);
        assertFalse(RampControl.seated(t, full));
        t = RampControl.seatClock(t, RampControl.SEAT_SEC[full] - 0.01, true, false, full, 1);
        assertFalse(RampControl.seated(t, full));
        t = RampControl.seatClock(t, 0.02, true, false, full, 1);
        assertTrue(RampControl.seated(t, full));
    }

    @Test
    public void rampKeepsRunningEmptyAndWhileTheSensorIsCovered() {
        assertFalse(RampControl.seated(RampControl.seatClock(9, 1, false, false, 0, 1), 0));
        assertEquals(0, RampControl.seatClock(9, 1, true, false, 1, 1), EPS);
    }

    @Test
    public void aFifthBallDoesNotRestartTheRamp() {
        int five = BallCounter.LIMIT + 1;
        assertTrue(RampControl.seated(RampControl.seatClock(9, 0.02, true, true, five, 0), five));
    }

    @Test
    public void frontRollerPushesBallFourInOnlyUntilTheKick() {
        assertTrue(RampControl.mouthFeeds(true, 0));
        assertFalse(RampControl.mouthFeeds(true, RampControl.KICK_DELAY_SEC));
        assertFalse(RampControl.mouthFeeds(false, 0));
    }

    @Test
    public void feedWinsOverOut() {
        assertEquals(1.0, RampControl.power(true, true, true, false), EPS);
        assertTrue(RampControl.gateOpen(true, true));
    }

    @Test
    public void idleHolds() {
        assertEquals(0, RampControl.power(false, false, false, false), EPS);
    }

    @Test
    public void outReverses() {
        assertEquals(-1.0, RampControl.power(false, true, false, false), EPS);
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
    public void feedClockPausesBeforeTheKickWhileTheFlywheelIsSlow() {
        assertEquals(0.2, RampControl.feedClock(0.2, 0.05, true, false), EPS);
        assertEquals(0.25, RampControl.feedClock(0.2, 0.05, true, true), EPS);
    }

    @Test
    public void feedClockFinishesAStartedKickEvenIfTheFlywheelDips() {
        assertEquals(DELAY + 0.05, RampControl.feedClock(DELAY, 0.05, true, false), EPS);
    }

    @Test
    public void feedClockResetsWhenFeedIsReleased() {
        assertEquals(0, RampControl.feedClock(DELAY + PULSE, 0.05, false, true), EPS);
    }

    @Test
    public void slowFlywheelClosesTheGateAndHoldsTheRampBeforeTheKick() {
        assertFalse(RampControl.feeding(true, false, 0.2));
        assertFalse(RampControl.gateOpen(RampControl.feeding(true, false, 0.2), false));
        assertEquals(0, RampControl.power(false, false, RampControl.feeding(true, false, 0.2), false), EPS);
    }

    @Test
    public void feedingNeedsFeedHeldAndSpeedOrAStartedKick() {
        assertTrue(RampControl.feeding(true, true, 0));
        assertTrue(RampControl.feeding(true, false, DELAY));
        assertFalse(RampControl.feeding(false, true, 0));
    }

    @Test
    public void volleyCountsAsDoneOnlyAfterTheWholeSequence() {
        assertFalse(RampControl.volleyDone(DELAY + PULSE - 0.001));
        assertTrue(RampControl.volleyDone(DELAY + PULSE));
    }
}
