package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.Locale;

/**
 * The intake roller (goBILDA 5203 1150 rpm, {@code frontIntake}) with jam reverse
 * ({@link IntakeControl}) and a ball count from a distance sensor at the mouth
 * ({@code intakeSensor}: a goBILDA 3124-0001-0001 laser distance sensor in digital mode on a
 * digital port, dial set to 50 mm before mounting (the pad covers it); {@link BallCounter}).
 * Without the sensor the intake still runs, but nothing stops it at 4 or spits the extra ball back out.
 * <p>
 * Two motors: the mouth ({@code frontIntake}, {@link IntakeControl}) and the ramp ({@code mainIntake}, goBILDA 5203,
 * {@link RampControl}); the ramp runs until the newest ball is seated, then waits for the next. The pinch gate
 * ({@code gate}) and kicker ({@code kicker}) are servos, both optional ({@code tryGet}).
 * <b>G403/G304:</b> neither servo is commanded until {@link #start()}; before that {@link #update} leaves them alone.
 * <p>
 * Never run on a robot.
 */
public class Intake {

    /** Checked on the robot with Mechanism Test (2026-12-21): FORWARD spat balls out, so it is reversed. */
    public static final DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.REVERSE;
    /** The {@code mainIntake} (ramp) motor. Checked on the robot 2026-12-21: FORWARD carried balls down, so it is reversed. */
    public static final DcMotorSimple.Direction RAMP_DIRECTION = DcMotorSimple.Direction.REVERSE;
    /** goBILDA 5203-2402-0005, 1150 rpm: both intake motors. */
    private static final double COUNTS_PER_REV = 145.1;
    static final double FREE_TICKS_PER_SEC = 1150 * COUNTS_PER_REV / 60.0;

    private final DcMotorEx motor;

    /**
     * Gate and kicker positions, measured on the robot with Servo Bench (gate 2026-12-15; kicker 2026-12-21 on its
     * new mount, each end 0.02 off its stop; arms fitted at 0.5 with
     * the servo programmer). <b>Never command past them:</b> the printed hard stops sit just beyond and would
     * take the overrun from a ~25 kgf·cm servo. Re-measure with Servo Bench if an arm is refitted.
     */
    /** Closed = in the ball path, holding the column back; open = swung out of the path to feed. */
    public static final double GATE_CLOSED = 0.53;
    public static final double GATE_OPEN = 0.47;
    public static final double KICK_DOWN = 0.42;
    public static final double KICK_UP = 0.78;

    private final DcMotorEx ramp;
    private final Servo gate;
    private final Servo kicker;
    private boolean started = false;
    private boolean gateOpen = false;
    /** Seconds of the current feed that counted ({@link RampControl#feedClock}); 0 when feed isn't held. */
    private double feedClock = 0;
    private boolean wasFeed = false;
    private double lastNow = Double.NaN;
    /** {@link RampControl#loadClock} and {@link RampControl#seatClock}, and the ramp power they integrate. */
    private double loadClock;
    private double seatClock;
    private double rampPower = 0;
    private final DigitalChannel sensor;
    private final IntakeControl control = new IntakeControl();
    private final BallCounter counter;
    private double power = 0;

    public Intake(HardwareMap hardwareMap, int startCount) {
        motor = hardwareMap.get(DcMotorEx.class, "frontIntake");
        motor.setDirection(DIRECTION);
        // Plain power; the encoder still reports velocity for jam detection.
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        ramp = hardwareMap.get(DcMotorEx.class, "mainIntake");
        ramp.setDirection(RAMP_DIRECTION);
        ramp.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        ramp.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        gate = hardwareMap.tryGet(Servo.class, "gate");
        kicker = hardwareMap.tryGet(Servo.class, "kicker");
        sensor = hardwareMap.tryGet(DigitalChannel.class, "intakeSensor");
        if (sensor != null) sensor.setMode(DigitalChannel.Mode.INPUT);
        counter = new BallCounter(startCount);
        // Pre-loads are placed by hand: ball 1 above the gate, the rest below it.
        loadClock = startCount > 0 ? RampControl.GATE_PASS_SEC : 0;
        seatClock = startCount > 0 ? RampControl.SEAT_SEC[1] : 0;   // the longest: already seated
    }

    /** Call from the OpMode's {@code start()}: first gate and kicker commands (gate as {@link #update} would, kicker down). */
    public void start() {
        started = true;
        setGate(RampControl.gateOpen(false, false, sensor != null, loadClock));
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
        double dt = Double.isNaN(lastNow) ? 0 : now - lastNow;
        feedClock = RampControl.feedClock(feedClock, wasFeed ? dt : 0, feed, shooterReady);
        wasFeed = feed;
        lastNow = now;
        boolean feeding = RampControl.feeding(feed, shooterReady, feedClock);
        // The sensor drives its output high when a ball is inside its threshold.
        boolean ballAtSensor = sensor != null && sensor.getState();
        if (sensor != null) counter.update(ballAtSensor, IntakeControl.countsDown(control.state(), wantOut));
        boolean full = sensor != null && counter.full();
        power = control.update(now, wantIn, wantOut, full, motor.getVelocity() / FREE_TICKS_PER_SEC);
        motor.setPower(power);
        loadClock = RampControl.loadClock(loadClock, dt, counter.count(), rampPower);
        seatClock = RampControl.seatClock(seatClock, dt, ballAtSensor, counter.count(), rampPower);
        boolean seated = sensor != null && RampControl.seated(seatClock, counter.count());
        rampPower = RampControl.power(wantIn, wantOut, feeding, seated);
        ramp.setPower(rampPower);
        if (started) {
            setGate(RampControl.gateOpen(feeding, wantOut, sensor != null, loadClock));
            if (kicker != null) kicker.setPosition(RampControl.kickerUp(feed, feedClock) ? KICK_UP : KICK_DOWN);
        }
    }

    private void setGate(boolean open) {
        gateOpen = open;
        if (gate != null) gate.setPosition(open ? GATE_OPEN : GATE_CLOSED);
    }

    public boolean isGateOpen() {
        return gateOpen;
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
        if (n >= 2) loadClock = RampControl.GATE_PASS_SEC;   // ball 1 must be above the gate already
    }

    public static final String LOG_HEADER =
            "sec,sensor,balls,gate_open,front_power,front_rpm,front_amps,main_power,main_rpm,main_amps,state";

    /** One {@link #LOG_HEADER} row. Reads both motor currents, which costs a few ms: for tests, not matches. */
    public String logRow(double now) {
        return String.format(Locale.US, "%.3f,%d,%d,%d,%.2f,%.0f,%.2f,%.2f,%.0f,%.2f,%s", now,
                sensor != null && sensor.getState() ? 1 : 0, counter.count(), gateOpen ? 1 : 0,
                power, motor.getVelocity() * 60 / COUNTS_PER_REV, motor.getCurrent(CurrentUnit.AMPS),
                rampPower, ramp.getVelocity() * 60 / COUNTS_PER_REV, ramp.getCurrent(CurrentUnit.AMPS), state());
    }

    public boolean hasSensor() {
        return sensor != null;
    }

    public IntakeControl.State state() {
        return control.state();
    }
}
