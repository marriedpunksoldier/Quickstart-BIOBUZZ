package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystems.Intake;

/**
 * Bench check for the pinch gate and kicker servos: which way they turn, and the real
 * open/up positions. Not a competition OpMode.
 * <p>
 * On START both go to 0.5 (gate closed, kicker down, as zeroed with the servo programmer).
 * gamepad1: A = switch between gate and kicker, dpad up/down = step the selected servo 0.01,
 * B = send it back to 0.5. Step slowly and stop when the arm nears its printed stop.
 * Copy the readings into {@link Intake}'s GATE_OPEN / KICK_UP (and GATE_CLOSED / KICK_DOWN).
 */
@Disabled // re-enable: delete this line
@TeleOp(name = "Servo Bench", group = "Test")
public class ServoBench extends OpMode {

    static final double STEP = 0.01;
    static final double ZERO = 0.5;

    private final String[] names = {"gate", "kicker"};
    private final double[] codeEnd = {Intake.GATE_OPEN, Intake.KICK_UP};
    private final Servo[] servos = new Servo[2];
    private final double[] pos = {ZERO, ZERO};
    private int sel = 0;
    private boolean lastA, lastB, lastUp, lastDown;

    @Override
    public void init() {
        for (int i = 0; i < 2; i++) servos[i] = hardwareMap.tryGet(Servo.class, names[i]);
        telemetry.addLine("A select, dpad up/down step 0.01, B back to 0.5");
    }

    @Override
    public void start() {
        for (int i = 0; i < 2; i++) if (servos[i] != null) servos[i].setPosition(ZERO);
    }

    @Override
    public void loop() {
        if (gamepad1.a && !lastA) sel = 1 - sel;
        if (gamepad1.dpad_up && !lastUp) pos[sel] = Range.clip(pos[sel] + STEP, 0, 1);
        if (gamepad1.dpad_down && !lastDown) pos[sel] = Range.clip(pos[sel] - STEP, 0, 1);
        if (gamepad1.b && !lastB) pos[sel] = ZERO;
        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;

        if (servos[sel] != null) servos[sel].setPosition(pos[sel]);

        for (int i = 0; i < 2; i++) {
            telemetry.addData((i == sel ? "> " : "  ") + names[i],
                    servos[i] == null ? "NOT FOUND" : String.format("%.2f  (code open/up %.3f)", pos[i], codeEnd[i]));
        }
        telemetry.update();
    }
}
