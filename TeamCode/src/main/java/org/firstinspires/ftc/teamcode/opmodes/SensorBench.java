package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DigitalChannel;

import org.firstinspires.ftc.teamcode.subsystems.BallCounter;

/**
 * Bench check for the mouth ball sensor (goBILDA 3124-0001-0001, digital mode, {@code intakeSensor}).
 * Moves nothing. Not a competition OpMode.
 * <p>
 * Set the dial BEFORE mounting: the pad covers the dial and the LED. Hold a target 40 mm from the lens and
 * turn the dial until this just changes to BALL; it should clear a little farther out. Then pass balls by
 * hand: each one should add exactly 1. gamepad1 A = count back to 0.
 * If it never changes, the sensor is on the port's other channel, or the dial is in its analog zone (blue LED).
 */
@TeleOp(name = "Sensor Bench", group = "Test")
public class SensorBench extends OpMode {

    private final BallCounter counter = new BallCounter(0);
    private DigitalChannel sensor;

    @Override
    public void init() {
        sensor = hardwareMap.tryGet(DigitalChannel.class, "intakeSensor");
        if (sensor != null) sensor.setMode(DigitalChannel.Mode.INPUT);
        telemetry.addData("intakeSensor", sensor == null ? "NOT FOUND in the robot config" : "found");
    }

    @Override
    public void loop() {
        if (sensor == null) {
            telemetry.addData("intakeSensor", "NOT FOUND in the robot config");
            return;
        }
        boolean ball = sensor.getState();
        if (gamepad1.a) counter.set(0);
        counter.update(ball, false);
        telemetry.addData("Sensor", ball ? "BALL (high)" : "clear (low)");
        telemetry.addData("Count", counter.count());
    }
}
