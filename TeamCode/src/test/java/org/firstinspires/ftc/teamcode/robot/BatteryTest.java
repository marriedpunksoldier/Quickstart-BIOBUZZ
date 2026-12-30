package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class BatteryTest {

    private double sensorVolts = 13.0;
    private int reads = 0;
    private final Battery battery = new Battery(() -> {
        reads++;
        return sensorVolts;
    });

    @Test
    public void initWarnsAboutALowBattery() {
        sensorVolts = Battery.LOW_AT_REST_VOLTS - 0.1;
        assertTrue(battery.initStatus(), battery.initStatus().contains("LOW"));
    }

    @Test
    public void initDoesNotWarnAboutAChargedBattery() {
        sensorVolts = Battery.LOW_AT_REST_VOLTS;
        assertFalse(battery.initStatus(), battery.initStatus().contains("LOW"));
    }

    @Test
    public void tellsOurUsedBatteryFromAFreshOne() {
        // Robot logs 2026-12-29 21:14:45 (used) and 21:13:15 (fresh), at rest.
        sensorVolts = 12.52;
        assertTrue(battery.initStatus().contains("LOW"));
        sensorVolts = 13.29;
        assertFalse(battery.initStatus().contains("LOW"));
    }

    @Test
    public void readsTheHubOnlyOncePerPeriod() {
        for (double t = 0; t < Battery.READ_PERIOD_SEC * 0.95; t += Battery.READ_PERIOD_SEC / 10) battery.update(t);
        assertEquals(1, reads);
        battery.update(Battery.READ_PERIOD_SEC * 1.01);
        assertEquals(2, reads);
    }

    @Test
    public void readsAgainAfterTheClockRestarts() {
        // AUTO calls resetRuntime() in start().
        battery.update(60);
        sensorVolts = 12.0;
        battery.update(0);
        assertEquals("12.00", battery.logRow());
    }

    @Test
    public void remembersTheLowestVoltageAfterItRecovers() {
        battery.update(0);
        sensorVolts = 10.8;
        battery.update(1);
        sensorVolts = 12.6;
        battery.update(2);
        assertEquals("12.6 V, lowest 10.8", battery.status());
        assertEquals("12.60", battery.logRow());
    }

    @Test
    public void aFailedReadingDoesNotCountAsAVoltage() {
        battery.update(0);
        sensorVolts = 0;   // a hub that doesn't answer reads 0
        battery.update(1);
        assertEquals("13.0 V, lowest 13.0", battery.status());
    }

    @Test
    public void aMissingSensorIsReportedAndLeavesTheLogColumnEmpty() {
        Battery missing = new Battery((java.util.function.DoubleSupplier) null);
        missing.update(0);
        assertEquals("NOT FOUND", missing.initStatus());
        assertEquals("NOT FOUND", missing.status());
        assertEquals("", missing.logRow());
    }
}
