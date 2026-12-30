package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class RampControlTest {
    private static final double EPS = 1e-9;

    @Test
    public void stopsOnceFullAndSeatedButStillFeedsAndSpits() {
        assertEquals(1.0, RampControl.power(true, false, false, false, 0), EPS);
        assertEquals(0, RampControl.power(true, false, false, true, 0), EPS);
        assertEquals(1.0, RampControl.power(true, false, true, true, SOFT), EPS);
        assertEquals(-1.0, RampControl.power(true, true, false, true, 0), EPS);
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
    public void rampDoesNotRunForBallFour() {
        // It can't grip ball 4 at the sensor, so it would only shove balls 1-3 into the finger.
        double t = RampControl.seatClock(9, 0.02, true, true, BallCounter.LIMIT, 0);
        assertTrue(RampControl.seated(t, BallCounter.LIMIT));
    }

    /** First trip time in a {seconds since the last row, amps} trace of a running ramp, or -1. */
    private static double firstTrip(double[][] trace) {
        double run = 0;
        double push = -1;
        for (double[] row : trace) {
            run = RampControl.runClock(run, row[0], 1, false);
            push = RampControl.pushClock(push, row[0], run, row[1]);
            if (RampControl.pushing(push)) return run;
        }
        return -1;
    }

    @Test
    public void stopsPushingSoonAfterAMiscountedPairFillsTheColumn() {
        // Robot log 2026-12-26 16:27:19: count said 2-3, the ramp pushed at 4 A for 0.35 s and ball 1 passed the finger.
        double trip = firstTrip(new double[][] {{0, 2.7}, {.042, 3.3}, {.037, 2.4}, {.037, 2.5}, {.042, 3.9}, {.036, 4.2}});
        assertEquals(0.194, trip, 0.001);
    }

    @Test
    public void normalLoadingAndItsSpinUpSpikeAreNotPushing() {
        // Same day, 15:45:34: balls 2 and 3 of a good run.
        assertEquals(-1, firstTrip(new double[][] {{0, 3.7}, {.042, 3.0}, {.035, 2.4}, {.033, 2.1}, {.037, 1.9}}), EPS);
        assertEquals(-1, firstTrip(new double[][] {{0, 1.0}, {.037, 3.7}, {.035, 2.6}, {.033, 2.4}, {.029, 2.5}}), EPS);
    }

    @Test
    public void oneBallClimbingTheV5FloorIsNotPushing() {
        // Robot logs 2026-12-29/30: each of these made the count jump from 1 to 3 or 4 at the old 3.0 A limit.
        assertEquals(-1, firstTrip(new double[][] {{.92, 1.7}, {.04, 1.8}, {.04, 2.1}, {.07, 2.7}, {.04, 3.3}}), EPS);
        assertEquals(-1, firstTrip(new double[][] {{3.96, 1.9}, {.05, 2.2}, {.05, 2.9}, {.04, 3.1}}), EPS);
        // The highest single reading, 3.6 A, with the belt too tight.
        assertEquals(-1, firstTrip(new double[][] {{2.0, 2.4}, {.05, 2.2}, {.05, 3.6}, {.06, 2.7}}), EPS);
    }

    @Test
    public void aPushMustLastWhateverTheLoopSpeed() {
        assertEquals(-1, firstTrip(new double[][] {{1, 2}, {.01, 4}, {.01, 4}, {.01, 4}, {.01, 2}}), EPS);
        assertTrue(firstTrip(new double[][] {{1, 2}, {.01, 4}, {.01, 4}, {.01, 4}, {.01, 4}, {.01, 4}}) > 0);
    }

    @Test
    public void oneCountedBallNeverJumpsToAFullRamp() {
        assertEquals(1, RampControl.countWhenPushing(1, true));
        assertEquals(1, RampControl.countWhenPushing(1, false));
    }

    @Test
    public void runClockRestartsWhenTheRampStopsReversesOrFeeds() {
        assertEquals(0.05, RampControl.runClock(0.03, 0.02, 1, false), EPS);
        assertEquals(0, RampControl.runClock(1, 0.02, 0, false), EPS);
        assertEquals(0, RampControl.runClock(1, 0.02, -1, false), EPS);
        assertEquals(0, RampControl.runClock(1, 0.02, 1, true), EPS);
    }

    @Test
    public void aPushMeansFullIfABallIsAtTheSensorAndAtLeastThreeIfNot() {
        assertEquals(4, RampControl.countWhenPushing(2, true));
        assertEquals(5, RampControl.countWhenPushing(5, true));
        assertEquals(3, RampControl.countWhenPushing(2, false));
        assertEquals(3, RampControl.countWhenPushing(0, false));
        assertEquals(3, RampControl.countWhenPushing(3, false));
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
        assertEquals(1.0, RampControl.power(true, true, true, false, SOFT), EPS);
        assertTrue(RampControl.gateOpen(true, true));
    }

    @Test
    public void idleHolds() {
        assertEquals(0, RampControl.power(false, false, false, false, 0), EPS);
    }

    @Test
    public void outReverses() {
        assertEquals(-1.0, RampControl.power(false, true, false, false, 0), EPS);
    }

    private static final double DELAY = RampControl.KICK_DELAY_SEC;
    private static final double PULSE = RampControl.KICK_PULSE_SEC;
    private static final double PERIOD = RampControl.KICK_PERIOD_SEC;
    private static final double SOFT = RampControl.SOFT_FEED_SEC;

    @Test
    public void feedStartsSlowlyToSpaceBallsOneAndTwoThenRunsFull() {
        double slow = RampControl.power(false, false, true, false, 0);
        assertTrue(slow > 0 && slow < 1);
        assertEquals(slow, RampControl.power(false, false, true, false, SOFT - 0.001), EPS);
        assertEquals(1.0, RampControl.power(false, false, true, false, SOFT), EPS);
    }

    @Test
    public void rampIsAtFullPowerBeforeTheFirstKick() {
        assertTrue(SOFT < DELAY);
    }

    @Test
    public void slowStartLeavesLoadingAndSpittingAtFullPower() {
        assertEquals(1.0, RampControl.power(true, false, false, false, 0), EPS);
        assertEquals(-1.0, RampControl.power(false, true, false, false, 0), EPS);
    }

    @Test
    public void kickRepeatsWhileFeedIsHeld() {
        // Robot log 2026-12-27 18:58:54: ball 4 arrived after the only kick and sat there until feed was pressed again.
        for (int kick = 0; kick < 5; kick++) {
            double up = DELAY + kick * PERIOD;
            assertFalse(RampControl.kickerUp(true, up - 0.01));
            assertTrue(RampControl.kickerUp(true, up + 0.01));
            assertTrue(RampControl.kickerUp(true, up + PULSE - 0.01));
            assertFalse(RampControl.kickerUp(true, up + PULSE + 0.01));
        }
    }

    @Test
    public void kickerHasTimeToDropClearOfTheBallPathBetweenKicks() {
        double swingSec = 0.4;   // the 95 degree swing, see KICK_PULSE_SEC
        assertTrue(PERIOD - PULSE >= swingSec + 0.2);
    }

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
        assertFalse(RampControl.kickerUp(true, DELAY + PERIOD - 0.01));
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
        assertEquals(0, RampControl.power(false, false, RampControl.feeding(true, false, 0.2), false, 0.2), EPS);
    }

    @Test
    public void feedingNeedsFeedHeldAndSpeedOrAStartedKick() {
        assertTrue(RampControl.feeding(true, true, 0));
        assertTrue(RampControl.feeding(true, false, DELAY));
        assertFalse(RampControl.feeding(false, true, 0));
    }

    @Test
    public void volleyCountsAsDoneOnlyAfterTheSecondKick() {
        assertFalse(RampControl.volleyDone(DELAY + PULSE));
        assertFalse(RampControl.volleyDone(DELAY + PERIOD + PULSE - 0.001));
        assertTrue(RampControl.volleyDone(DELAY + PERIOD + PULSE + 0.001));
    }

    @Test
    public void releasingFeedOnceTheKickerHasStartedEmptiesTheCount() {
        // Robot runs 19:35:02 and 19:36:44 on 2026-12-26: all 4 fired, feed let go before the kick ended, count stuck at 4.
        assertTrue(RampControl.releaseEmpties(RampControl.KICK_DELAY_SEC));
        assertTrue(RampControl.releaseEmpties(RampControl.KICK_DELAY_SEC + 0.2));
    }

    @Test
    public void releasingFeedBeforeTheKickerKeepsTheCount() {
        assertFalse(RampControl.releaseEmpties(0));
        assertFalse(RampControl.releaseEmpties(RampControl.KICK_DELAY_SEC - 0.05));
    }
}
