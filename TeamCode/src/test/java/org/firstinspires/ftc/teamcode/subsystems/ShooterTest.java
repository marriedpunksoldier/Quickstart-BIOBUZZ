package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class ShooterTest {

    @Test
    public void feedingStartsOnlyOnceTheFlywheelIsUpToSpeed() {
        assertFalse(Shooter.feedReady(false, 2914, 3000));
        assertTrue(Shooter.feedReady(false, 2940, 3000));
    }

    @Test
    public void speedWobbleWithNoBallDoesNotPauseTheFeed() {
        // Robot log 2026-12-26 17:19:28: these dips shut the gate 3 times with no ball aboard.
        boolean ready = true;
        for (double rpm : new double[] {3000, 2914, 2957, 2914, 3043, 2914}) {
            ready = Shooter.feedReady(ready, rpm, 3000);
            assertTrue("paused at " + rpm, ready);
        }
    }

    @Test
    public void aShotPausesTheFeedUntilTheFlywheelIsBackToSpeed() {
        // Robot log 2026-12-26 17:22:06, one ball.
        double[] rpm = {2829, 2786, 2786, 2829, 2871, 2914, 2957};
        boolean ready = true;
        for (int i = 0; i < rpm.length; i++) {
            ready = Shooter.feedReady(ready, rpm[i], 3000);
            assertEquals("at " + rpm[i], i == rpm.length - 1, ready);
        }
    }

    @Test
    public void neverReadyWithTheFlywheelOff() {
        assertFalse(Shooter.feedReady(true, 3000, 0));
    }

    @Test
    public void logRowHasOneValuePerHeaderColumn() {
        String row = Shooter.formatLogRow(3000, 2914.3, 2957.1, 4.256, 3.9);
        assertEquals("3000,2914,2957,4.26,3.90,0", row);
        assertEquals(Shooter.LOG_HEADER.split(",").length, row.split(",").length);
    }

    @Test
    public void logRowReadyColumnMatchesTheGatesAtSpeedRule() {
        assertEquals("3000,2940,2900,1.00,1.00,1", Shooter.formatLogRow(3000, 2940, 2900, 1, 1));
        assertEquals("0,500,500,0.00,0.00,0", Shooter.formatLogRow(0, 500, 500, 0, 0));
    }
}
