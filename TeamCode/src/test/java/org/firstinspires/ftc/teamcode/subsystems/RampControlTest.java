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

    private static final double PASS = RampControl.GATE_PASS_SEC;

    private static boolean gate(double loadClock) {
        return RampControl.gateOpen(false, false, true, loadClock);
    }

    @Test
    public void gateStaysOpenUntilTheFirstBallHasPassedIt() {
        double clock = RampControl.loadClock(0, 5.0, 0, 1);   // ramp running empty
        assertTrue(gate(clock));
        clock = RampControl.loadClock(clock, PASS / 2, 1, 1);
        assertTrue(gate(clock));
        clock = RampControl.loadClock(clock, PASS / 2 + 0.001, 1, 1);
        assertFalse(gate(clock));
        assertFalse(gate(RampControl.loadClock(clock, 1.0, 2, 1)));
    }

    @Test
    public void aStoppedRampPausesTheGateDelay() {
        assertEquals(0.1, RampControl.loadClock(0.1, 3.0, 1, 0), EPS);
    }

    @Test
    public void reversingTheRampUndoesTheGateDelay() {
        assertTrue(gate(RampControl.loadClock(PASS, PASS / 2, 1, -1)));
        assertEquals(0, RampControl.loadClock(PASS, 10.0, 1, -1), EPS);
    }

    @Test
    public void anEmptyRobotReopensTheGate() {
        assertTrue(gate(RampControl.loadClock(PASS, 0.02, 0, 0)));
    }

    @Test
    public void withoutTheSensorTheGateStaysClosedUntilFeedOrOut() {
        assertFalse(RampControl.gateOpen(false, false, false, 0));
        assertTrue(RampControl.gateOpen(true, false, false, 0));
        assertTrue(RampControl.gateOpen(false, true, false, PASS));
    }

    @Test
    public void rampRunsUntilEachBallIsSeatedThenWaitsForTheNext() {
        for (int balls = 1; balls <= BallCounter.LIMIT; balls++) {
            double t = RampControl.seatClock(9, 0.02, true, balls, 1);    // new ball at the sensor: start again
            assertFalse(RampControl.seated(t, balls));
            t = RampControl.seatClock(t, RampControl.SEAT_SEC[balls] - 0.01, false, balls, 1);
            assertFalse(RampControl.seated(t, balls));
            t = RampControl.seatClock(t, 0.02, false, balls, 1);
            assertTrue(RampControl.seated(t, balls));
            assertTrue(RampControl.seated(RampControl.seatClock(t, 5.0, false, balls, 0), balls));
        }
    }

    @Test
    public void rampKeepsRunningEmptyAndWhileTheSensorIsCovered() {
        assertFalse(RampControl.seated(RampControl.seatClock(9, 1, false, 0, 1), 0));
        assertEquals(0, RampControl.seatClock(9, 1, true, 1, 1), EPS);    // FLOWER: 4 touching balls count as 1
    }

    @Test
    public void aFifthBallDoesNotRestartTheRamp() {
        assertTrue(RampControl.seated(RampControl.seatClock(9, 0.02, true, BallCounter.LIMIT + 1, 0), BallCounter.LIMIT + 1));
    }

    @Test
    public void rampRunsLongEnoughForBallOneToClearTheGate() {
        assertTrue(RampControl.SEAT_SEC[1] > RampControl.GATE_PASS_SEC);
    }

    @Test
    public void feedWinsOverOut() {
        assertEquals(1.0, RampControl.power(true, true, true, false), EPS);
        assertTrue(RampControl.gateOpen(true, false, true, PASS));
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
        assertFalse(RampControl.gateOpen(RampControl.feeding(true, false, 0.2), false, true, PASS));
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
