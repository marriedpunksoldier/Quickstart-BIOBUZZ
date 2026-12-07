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

    /** The mouth motor drives the paddles through a 1:1 belt: flip this if the paddles spit balls out. */
    public static final DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.FORWARD;
    /** The {@code ramp} motor on the right wall; its sense is unknown: flip this if the ramp carries balls down. */
    public static final DcMotorSimple.Direction RAMP_DIRECTION = DcMotorSimple.Direction.FORWARD;
    /** 1150 rpm × 145.1 counts/rev (goBILDA 5203-2402-0005) / 60. */
    static final double FREE_TICKS_PER_SEC = 1150 * 145.1 / 60.0;

    private final DcMotorEx motor;

    /** goBILDA Torque servo (2000-0025-0002) travel for positions 0..1. */
    static final double SERVO_RANGE_DEG = 300;
    /**
     * Gate and kicker positions. <b>PLACEHOLDERS:</b> each pair spans exactly the CAD swing (gate 15°, kicker 95°)
     * centred on 0.5, but the servo's zero and direction are unknown. Before the arms go on, bench-check each
     * servo with its arm unscrewed from the hub: find the positions that put it at closed/open (down/up), then
     * fit the arm. <b>Never command past the CAD swing:</b> the printed hard stops sit 0.5 mm (gate) and 0.25 mm
     * (kicker) past it and would take the overrun from a ~25 kgf·cm servo. Here {@link #GATE_OPEN} is the open
     * end and {@link #KICK_UP} the up end; if the bench shows a servo turns the other way, swap the pair.
     */
    public static final double GATE_CLOSED = 0.5 - 15 / SERVO_RANGE_DEG / 2;
    public static final double GATE_OPEN = 0.5 + 15 / SERVO_RANGE_DEG / 2;
    public static final double KICK_DOWN = 0.5 - 95 / SERVO_RANGE_DEG / 2;
    public static final double KICK_UP = 0.5 + 95 / SERVO_RANGE_DEG / 2;

    private final DcMotorEx ramp;
    private final Servo gate;
    private final Servo kicker;
    private boolean started = false;
    /** Seconds of the current feed that counted ({@link RampControl#feedClock}); 0 when feed isn't held. */
    private double feedClock = 0;
    private boolean wasFeed = false;
    private double lastNow = 0;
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
        ramp.setDirection(RAMP_DIRECTION);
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

    /**
     * Call every loop. {@code wantOut} wins over {@code wantIn}; {@code feed} wins over both on the ramp.
     * A held feed runs the kicker sequence ({@link RampControl#kickerUp}); releasing it after the whole
     * sequence sets the count to 0, as AUTO does after FIRE. {@code shooterReady} (the flywheel is at speed)
     * gates each ball: while it's false before the kick, the gate closes, the ramp holds and the clock waits.
     */
    public void update(double now, boolean wantIn, boolean wantOut, boolean feed, boolean shooterReady) {
        if (!feed && wasFeed && RampControl.volleyDone(feedClock)) counter.set(0);
        feedClock = RampControl.feedClock(feedClock, wasFeed ? now - lastNow : 0, feed, shooterReady);
        wasFeed = feed;
        lastNow = now;
        boolean feeding = RampControl.feeding(feed, shooterReady, feedClock);
        // The sensor drives its output high when a ball is inside its threshold.
        if (sensor != null) counter.update(sensor.getState(), IntakeControl.countsDown(control.state(), wantOut));
        boolean full = sensor != null && counter.full();
        power = control.update(now, wantIn, wantOut, full, motor.getVelocity() / FREE_TICKS_PER_SEC);
        motor.setPower(power);
        ramp.setPower(RampControl.power(wantIn, wantOut, feeding));
        if (started) {
            if (gate != null) gate.setPosition(RampControl.gateOpen(feeding) ? GATE_OPEN : GATE_CLOSED);
            if (kicker != null) kicker.setPosition(RampControl.kickerUp(feed, feedClock) ? KICK_UP : KICK_DOWN);
        }
    }

    /** The held feed has run the whole kicker sequence. */
    public boolean volleyDone() {
        return RampControl.volleyDone(feedClock);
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
