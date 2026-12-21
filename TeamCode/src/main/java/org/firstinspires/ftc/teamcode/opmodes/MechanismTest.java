package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.RampControl;

/**
 * Checks the gate and kicker at the positions {@link Intake} uses. No motors run. Not a competition OpMode.
 * <p>
 * gamepad1: X = gate open/closed, Y = kicker up/down, hold right bumper = the real feed sequence
 * (gate opens, kicker rises after {@link RampControl#KICK_DELAY_SEC} for {@link RampControl#KICK_PULSE_SEC},
 * then drops even while held). START puts the gate closed and the kicker down.
 */
@Disabled // re-enable: delete this line
@TeleOp(name = "Servo Test", group = "Test")
public class ServoTest extends OpMode {

    private Servo gate;
    private Servo kicker;
    private boolean gateOpen, kickerUp, lastX, lastY;
    private final ElapsedTime held = new ElapsedTime();

    @Override
    public void init() {
        gate = hardwareMap.get(Servo.class, "gate");
        kicker = hardwareMap.get(Servo.class, "kicker");
        telemetry.addLine("X gate, Y kicker, hold RB = feed sequence");
    }

    @Override
    public void loop() {
        if (gamepad1.x && !lastX) gateOpen = !gateOpen;
        if (gamepad1.y && !lastY) kickerUp = !kickerUp;
        lastX = gamepad1.x;
        lastY = gamepad1.y;

        boolean feed = gamepad1.right_bumper;
        if (!feed) held.reset();
        double t = held.seconds();
        boolean g = feed ? RampControl.gateOpen(true) : gateOpen;
        boolean k = feed ? RampControl.kickerUp(true, t) : kickerUp;

        gate.setPosition(g ? Intake.GATE_OPEN : Intake.GATE_CLOSED);
        kicker.setPosition(k ? Intake.KICK_UP : Intake.KICK_DOWN);

        telemetry.addData("Gate", g ? "OPEN %.2f" : "CLOSED %.2f", g ? Intake.GATE_OPEN : Intake.GATE_CLOSED);
        telemetry.addData("Kicker", k ? "UP %.2f" : "DOWN %.2f", k ? Intake.KICK_UP : Intake.KICK_DOWN);
        if (feed) telemetry.addData("Feed held (s)", "%.2f%s", t, RampControl.volleyDone(t) ? "  done" : "");
        telemetry.update();
    }
}
