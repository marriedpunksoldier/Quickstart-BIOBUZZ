package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import java.util.Iterator;
import java.util.Locale;
import java.util.function.DoubleSupplier;

/**
 * Battery voltage for telemetry, the INIT warning and the TeleOp log. A tired battery slows the flywheel, so later
 * balls fall short. Only informs: nothing on the robot changes with the voltage.
 */
public class Battery {

    /**
     * Below this at rest (INIT, nothing running), swap the battery before a match. Between our fresh battery (13.29 V)
     * and a used one (12.52 V), robot logs 2026-12-29. One reading of each, so still rough.
     */
    static final double LOW_AT_REST_VOLTS = 12.8;

    /** Each reading is its own request to the hub (bulk caching doesn't cover it), so don't make one every loop. */
    static final double READ_PERIOD_SEC = 0.1;

    /** Null if the robot has no voltage sensor. */
    private final DoubleSupplier sensor;
    private double volts = Double.NaN;
    private double lowest = Double.NaN;
    private double lastRead = Double.NaN;

    public Battery(HardwareMap hardwareMap) {
        this(firstSensor(hardwareMap));
    }

    Battery(DoubleSupplier sensor) {
        this.sensor = sensor;
    }

    private static DoubleSupplier firstSensor(HardwareMap hardwareMap) {
        Iterator<VoltageSensor> sensors = hardwareMap.voltageSensor.iterator();
        return sensors.hasNext() ? sensors.next()::getVoltage : null;
    }

    /** Call every loop. {@code now} is the OpMode runtime in seconds; it may restart from 0. */
    public void update(double now) {
        double sinceRead = now - lastRead;
        if (sinceRead >= 0 && sinceRead < READ_PERIOD_SEC) return;   // false on the first call (NaN)
        lastRead = now;
        read();
    }

    /** Reads now and says whether the battery is charged enough to start a match. Call in INIT, with nothing running. */
    public String initStatus() {
        read();
        if (Double.isNaN(volts)) return status();
        return String.format(Locale.US, "%.1f V%s", volts, volts < LOW_AT_REST_VOLTS ? " - LOW, swap the battery" : "");
    }

    /** Voltage now and the lowest seen since INIT. */
    public String status() {
        if (sensor == null) return "NOT FOUND";
        if (Double.isNaN(volts)) return "NO READING";
        return String.format(Locale.US, "%.1f V, lowest %.1f", volts, lowest);
    }

    public static final String LOG_HEADER = "battery_volts";

    /** The latest reading, or empty if there is none. */
    public String logRow() {
        return Double.isNaN(volts) ? "" : String.format(Locale.US, "%.2f", volts);
    }

    private void read() {
        double reading = sensor == null ? 0 : sensor.getAsDouble();
        if (reading <= 0) return;   // a hub that doesn't answer reads 0: keep the last good value
        volts = reading;
        lowest = Double.isNaN(lowest) ? reading : Math.min(lowest, reading);
    }
}
