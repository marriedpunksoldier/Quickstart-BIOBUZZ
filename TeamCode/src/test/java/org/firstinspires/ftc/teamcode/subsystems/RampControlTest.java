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

    @Test
    public void kickerOnlyWhenFeeding() {
        assertFalse(RampControl.kickerUp(false));
        assertTrue(RampControl.kickerUp(true));
    }
}
