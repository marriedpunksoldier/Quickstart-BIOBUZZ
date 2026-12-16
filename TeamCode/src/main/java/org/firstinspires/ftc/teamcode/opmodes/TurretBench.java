package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

/**
 * Bench check for the turret servo ({@code turretGear}): find the position that faces the robot front,
 * the left and right limits (before wires pull or the turret hits anything), and the real travel.
 * Not a competition OpMode.
 * <p>
 * START sends the servo to 0.5, as TeleOp does. gamepad1: dpad left/right = step 0.01 (~1 deg of turret),
 * dpad up/down = step 0.05, B = back to 0.5. Read the position off the screen at each point. The angle
 * shown is the code's estimate from {@link TurretSubsystem#TURRET_RANGE_DEG}; measure the real one with a
 * protractor at two positions to calibrate it.
 */
@Disabled
@TeleOp(name = "Turret Bench", group = "Test")
public class TurretBench extends OpMode {

    static final double FINE = 0.01;
    static final double COARSE = 0.05;

    private Servo servo;
    private double pos = TurretSubsystem.TURRET_CENTER;
    private boolean lastL, lastR, lastU, lastD, lastB;

    @Override
    public void init() {
        servo = hardwareMap.get(Servo.class, "turretGear");
        telemetry.addLine("dpad L/R 0.01, U/D 0.05, B back to 0.5");
    }

    @Override
    public void start() {
        servo.setPosition(pos);
    }

    @Override
    public void loop() {
        if (gamepad1.dpad_left && !lastL) pos -= FINE;
        if (gamepad1.dpad_right && !lastR) pos += FINE;
        if (gamepad1.dpad_down && !lastD) pos -= COARSE;
        if (gamepad1.dpad_up && !lastU) pos += COARSE;
        if (gamepad1.b && !lastB) pos = TurretSubsystem.TURRET_CENTER;
        pos = Range.clip(pos, 0, 1);
        lastL = gamepad1.dpad_left;
        lastR = gamepad1.dpad_right;
        lastU = gamepad1.dpad_up;
        lastD = gamepad1.dpad_down;
        lastB = gamepad1.b;

        servo.setPosition(pos);
        telemetry.addData("Position", "%.2f", pos);
        telemetry.addData("Turret (code estimate)", "%.1f deg from 0.5",
                (TurretSubsystem.TURRET_CENTER - pos) * TurretSubsystem.TURRET_RANGE_DEG);
        telemetry.update();
    }
}
