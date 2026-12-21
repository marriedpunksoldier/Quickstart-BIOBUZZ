package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Wedge;

/**
 * Bench check for the wedge, pinch gate and kicker servos: which way they turn, and their real
 * end positions. Not a competition OpMode.
 * <p>
 * Nothing moves on START. A servo's first command is a full-speed jump to 0.5, so before it have the
 * arm off or resting mid-swing, hands clear.
 * gamepad1: A = next servo, B = send it to 0.5 (always the first command), then dpad up/down = step 0.01.
 * Step slowly and stop when the arm nears its printed stop.
 * Gate and kicker readings go into {@link Intake}'s GATE_* / KICK_*, the wedge's into {@link Wedge}.
 */
@Disabled // re-enable: delete this line
@TeleOp(name = "Servo Bench", group = "Test")
public class ServoBench extends OpMode {

    static final double STEP = 0.01;
    static final double ZERO = 0.5;

    private final String[] names = {"wedge", "gate", "kicker"};
    private final String[] inCode = {Wedge.DOWN + " / " + Wedge.STOWED, Intake.GATE_CLOSED + " / " + Intake.GATE_OPEN,
            Intake.KICK_DOWN + " / " + Intake.KICK_UP};
    private final Servo[] servos = new Servo[names.length];
    private final double[] pos = {ZERO, ZERO, ZERO};
    /** Has had its first command (B); until then the dpad does nothing. */
    private final boolean[] live = new boolean[names.length];
    private int sel = 0;
    private boolean lastA, lastB, lastUp, lastDown;

    @Override
    public void init() {
        for (int i = 0; i < names.length; i++) servos[i] = hardwareMap.tryGet(Servo.class, names[i]);
        telemetry.addLine("A next servo, B go to 0.5 (JUMPS: hands clear), then dpad up/down step 0.01");
    }

    @Override
    public void loop() {
        if (gamepad1.a && !lastA) sel = (sel + 1) % names.length;
        if (live[sel] && gamepad1.dpad_up && !lastUp) pos[sel] = Range.clip(pos[sel] + STEP, 0, 1);
        if (live[sel] && gamepad1.dpad_down && !lastDown) pos[sel] = Range.clip(pos[sel] - STEP, 0, 1);
        if (gamepad1.b && !lastB) {
            pos[sel] = ZERO;
            live[sel] = true;
        }
        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;

        if (live[sel] && servos[sel] != null) servos[sel].setPosition(pos[sel]);

        for (int i = 0; i < names.length; i++) {
            String reading = servos[i] == null ? "NOT FOUND"
                    : live[i] ? String.format("%.2f", pos[i]) : "not commanded, press B";
            telemetry.addData((i == sel ? "> " : "  ") + names[i], reading + "  (in code: " + inCode[i] + ")");
        }
        telemetry.update();
    }
}
