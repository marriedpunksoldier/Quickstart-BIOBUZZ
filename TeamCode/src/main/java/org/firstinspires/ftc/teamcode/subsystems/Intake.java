package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * The intake roller (goBILDA 5203 1150 rpm, {@code intake}) with jam reverse
 * ({@link IntakeControl}) and a ball count from a distance sensor at the mouth
 * ({@code intakeSensor}: a goBILDA 3124-0001-0001 laser distance sensor in digital mode on a
 * digital port, pot near its 25 mm minimum; {@link BallCounter}).
 * Without the sensor the intake still runs, but nothing stops it at 4 or spits the extra ball back out.
 * <p>
 * Two motors: the mouth ({@code intake}, {@link IntakeControl}) and the ramp ({@code ramp}, goBILDA 5203,
 * {@link RampControl}); the ramp keeps running when the mouth is full. The pinch gate
 * ({@code intakeGate}) and kicker ({@code intakeKicker}) are servos, both optional ({@code tryGet}).
 * <b>G403/G304:</b> neither servo is commanded until {@link #start()}; before that {@link #update} leaves them alone.
 * <p>
 * Never run on a robot.
 */
public class Intake {

    /** The motor stands up through miters and turns the other way: flip this if the roller spits balls out. */
    public static final DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.FORWARD;
    /** 1150 rpm × 145.1 counts/rev (goBILDA 5203-2402-0005) / 60. */
    static final double FREE_TICKS_PER_SEC = 1150 * 145.1 / 60.0;

    private final DcMotorEx motor;
    /** Placeholders, tuned on the robot. */
    public static final double GATE_OPEN = 0.7;
    public static final double GATE_CLOSED = 0.3;
    public static final double KICK_UP = 0.8;
    public static final double KICK_DOWN = 0.2;

    private final DcMotorEx ramp;
    private final Servo gate;
    private final Servo kicker;
    private boolean started = false;
    private final DigitalChannel sensor;
    private final IntakeControl control = new IntakeControl();
    private final BallCounter counter;
    private double power = 0;

    public Intake(HardwareMap hardwareMap, int startCount) {
        motor = hardwareMap.get(DcMotorEx.class, "intake");
        motor.setDirection(DIRECTION);
        // Plain power; the encoder still reports velocity for jam detection.
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        ramp = hardwareMap.get(DcMotorEx.class, "ramp");
        ramp.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        ramp.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        gate = hardwareMap.tryGet(Servo.class, "intakeGate");
        kicker = hardwareMap.tryGet(Servo.class, "intakeKicker");
        sensor = hardwareMap.tryGet(DigitalChannel.class, "intakeSensor");
        if (sensor != null) sensor.setMode(DigitalChannel.Mode.INPUT);
        counter = new BallCounter(startCount);
    }

    /** Call from the OpMode's {@code start()}: first gate and kicker commands (closed, down). */
    public void start() {
        started = true;
        if (gate != null) gate.setPosition(GATE_CLOSED);
        if (kicker != null) kicker.setPosition(KICK_DOWN);
    }

    /** Call every loop. {@code wantOut} wins over {@code wantIn}; {@code feed} wins over both on the ramp. */
    public void update(double now, boolean wantIn, boolean wantOut, boolean feed) {
        // The sensor drives its output high when a ball is inside its threshold.
        if (sensor != null) counter.update(sensor.getState(), IntakeControl.countsDown(control.state(), wantOut));
        boolean full = sensor != null && counter.full();
        power = control.update(now, wantIn, wantOut, full, motor.getVelocity() / FREE_TICKS_PER_SEC);
        motor.setPower(power);
        ramp.setPower(RampControl.power(wantIn, wantOut, feed));
        if (started) {
            if (gate != null) gate.setPosition(RampControl.gateOpen(feed) ? GATE_OPEN : GATE_CLOSED);
            if (kicker != null) kicker.setPosition(RampControl.kickerUp(feed) ? KICK_UP : KICK_DOWN);
        }
    }

    public int count() {
        return counter.count();
    }

    /** After a volley, or when the drivers correct a miscount. */
    public void setCount(int n) {
        counter.set(n);
    }

    public boolean hasSensor() {
        return sensor != null;
    }

    public IntakeControl.State state() {
        return control.state();
    }
}
