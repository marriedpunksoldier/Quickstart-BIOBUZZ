package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.subsystems.DriveUtils;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.RampControl;
import org.firstinspires.ftc.teamcode.subsystems.Wedge;

import java.util.Locale;

/**
 * Checks the wedge, both intake motors, the gate and the kicker one at a time, at the positions and
 * directions the real code uses. Needs no drive, turret or shooter. Not a competition OpMode.
 * <p>
 * gamepad1:
 * <ul>
 *   <li>Right/left trigger = front intake in/out; left stick up/down = main intake (ramp) up/down.
 *       Both follow how far you push.</li>
 *   <li>X = gate, Y = kicker: the first press sends it home (closed / down), then each press switches it.</li>
 *   <li>Hold left bumper = wedge down, release = stowed.</li>
 *   <li>Hold right bumper = the real gate and kicker feed sequence (press X and Y once first).</li>
 * </ul>
 * Nothing moves on START. Press X first: if the kicker moves instead of the gate, their cables or config
 * names are crossed, and pressing Y would drive the gate into its hard stop.
 */
@TeleOp(name = "Mechanism Test", group = "Test")
public class MechanismTest extends OpMode {

    /** goBILDA 5203 1150 rpm. */
    private static final double COUNTS_PER_REV = 145.1;

    private DcMotorEx front, main;
    private Servo gate, kicker;
    private Wedge wedge;
    /** False until the servo's first button press; it isn't commanded before that. */
    private boolean gateLive, kickerLive, wedgeLive;
    private boolean gateOpen, kickerUp, lastX, lastY;
    private final ElapsedTime held = new ElapsedTime();

    @Override
    public void init() {
        front = motor("frontIntake", Intake.DIRECTION);
        main = motor("mainIntake", Intake.RAMP_DIRECTION);
        gate = hardwareMap.tryGet(Servo.class, "gate");
        kicker = hardwareMap.tryGet(Servo.class, "kicker");
        wedge = new Wedge(hardwareMap);
        telemetry.addData("frontIntake", found(front != null));
        telemetry.addData("mainIntake", found(main != null));
        telemetry.addData("gate", found(gate != null));
        telemetry.addData("kicker", found(kicker != null));
        telemetry.addData("wedge", found(wedge.isConnected()));
        addControls();
    }

    @Override
    public void loop() {
        double frontPower = gamepad1.right_trigger - gamepad1.left_trigger;
        double mainPower = DriveUtils.applyDeadzone(-gamepad1.left_stick_y);
        if (front != null) front.setPower(frontPower);
        if (main != null) main.setPower(mainPower);

        if (gamepad1.x && !lastX) {
            gateOpen = gateLive && !gateOpen;
            gateLive = true;
        }
        if (gamepad1.y && !lastY) {
            kickerUp = kickerLive && !kickerUp;
            kickerLive = true;
        }
        lastX = gamepad1.x;
        lastY = gamepad1.y;

        boolean feed = gamepad1.right_bumper && gateLive && kickerLive;
        if (!feed) held.reset();
        double t = held.seconds();
        boolean g = feed ? RampControl.gateOpen(true) : gateOpen;
        boolean k = feed ? RampControl.kickerUp(true, t) : kickerUp;
        if (gateLive && gate != null) gate.setPosition(g ? Intake.GATE_OPEN : Intake.GATE_CLOSED);
        if (kickerLive && kicker != null) kicker.setPosition(k ? Intake.KICK_UP : Intake.KICK_DOWN);

        boolean wedgeDown = gamepad1.left_bumper;
        wedgeLive |= wedgeDown;
        if (wedgeLive) wedge.setDown(wedgeDown);

        telemetry.addData("Front intake", describe(front, frontPower));
        telemetry.addData("Main intake", describe(main, mainPower));
        telemetry.addData("Gate", describe(gate != null, gateLive,
                g ? "OPEN " + Intake.GATE_OPEN : "CLOSED " + Intake.GATE_CLOSED));
        telemetry.addData("Kicker", describe(kicker != null, kickerLive,
                k ? "UP " + Intake.KICK_UP : "DOWN " + Intake.KICK_DOWN));
        telemetry.addData("Wedge", describe(wedge.isConnected(), wedgeLive,
                wedgeDown ? "DOWN " + Wedge.DOWN : "STOWED " + Wedge.STOWED));
        if (feed) telemetry.addData("Feed held", "%.2f s%s", t, RampControl.volleyDone(t) ? "  done" : "");
        addControls();
    }

    private DcMotorEx motor(String name, DcMotorSimple.Direction direction) {
        DcMotorEx m = hardwareMap.tryGet(DcMotorEx.class, name);
        if (m == null) return null;
        m.setDirection(direction);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        return m;
    }

    private void addControls() {
        telemetry.addLine("RT/LT front intake in/out, left stick up/down main intake");
        telemetry.addLine("X gate (press FIRST), Y kicker, hold LB wedge down, hold RB feed sequence");
        telemetry.update();
    }

    private static String found(boolean isFound) {
        return isFound ? "OK" : "NOT FOUND in the robot config";
    }

    private static String describe(DcMotorEx m, double power) {
        if (m == null) return found(false);
        return String.format(Locale.US, "power %.2f, %.0f rpm, %.1f A",
                power, m.getVelocity() * 60 / COUNTS_PER_REV, m.getCurrent(CurrentUnit.AMPS));
    }

    private static String describe(boolean isFound, boolean isLive, String position) {
        if (!isFound) return found(false);
        return isLive ? position : "not commanded yet";
    }
}
