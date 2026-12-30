package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.Locale;

/**
 * The flywheel: two bare goBILDA 5000-series motors, one on each end of the
 * shaft through 1:1 miters, so the left encoder reads the flywheel directly.
 * Same wiring as {@code ShooterBench}; if the bench test shows one motor is
 * enough, drop {@code shooterRight}.
 * <p>
 * Optional {@code indicator}: the goBILDA RGB Indicator Light (3118-0808-0002) on a servo port, as in DECODE.
 * {@link #update()} shows green while the flywheel is at speed.
 */
public class Shooter {

    /** goBILDA spec: 28 counts per rev at the output shaft (no gearbox). */
    public static final double COUNTS_PER_REV = 28.0;

    /** The motors face each other across the shaft, so one turns the other way. */
    public static final DcMotorSimple.Direction LEFT_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction RIGHT_DIRECTION = DcMotorSimple.Direction.REVERSE;

    /** "At speed" means within 2% of target, the bench sheet's recovery line. */
    static final double READY_FRACTION = 0.98;

    /**
     * Once feeding, a drop below 95% of target is a shot, and the feed waits for {@link #READY_FRACTION} again. Robot
     * logs 2026-12-26 at 3000 RPM: 2914 at worst with no ball, 2700-2829 after nearly every shot, back in 0.2-0.3 s.
     */
    static final double SHOT_FRACTION = 0.95;

    /**
     * Speed control gains (TUNE). The hub's defaults have no feedforward, so their integral overshot to 3343 RPM on
     * spin-up and 3257 after a shot (target 3100, logs 2026-12-28). F should nearly hold the speed alone; P recovers from
     * a shot; the small I trims the rest. F 16 was stable but settled at 3161 with no balls (log 2026-12-29 20:39), so
     * 14.5 is an estimate from that log: check it with another no-ball run.
     */
    static final double VELOCITY_P = 80;
    static final double VELOCITY_I = 0.6;
    static final double VELOCITY_D = 0;
    static final double VELOCITY_F = 14.5;

    /** Driver speed steps. The usable window at 46 in is only about +-70 RPM, so 100 would jump over it. */
    static final double RPM_STEP = 50;
    static final double MIN_SHOT_RPM = 2000;
    /** Highest speed a driver can pick; the wheel has never run above 3000 RPM, so go up in steps. */
    static final double MAX_SHOT_RPM = 4000;

    /** DECODE's tested light positions (2025-26 TeleOp and AUTO). */
    public static final double INDICATOR_GREEN = 0.500;
    public static final double INDICATOR_OFF = 0.28;

    private final DcMotorEx left;
    private final DcMotorEx right;
    private final Servo indicator;
    private double targetRpm = 0;
    private boolean feedReady = false;

    public Shooter(HardwareMap hardwareMap) {
        left = hardwareMap.get(DcMotorEx.class, "shooterLeft");
        right = hardwareMap.get(DcMotorEx.class, "shooterRight");
        for (DcMotorEx m : new DcMotorEx[] {left, right}) {
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            // Coast down: braking a flywheel shocks the miters.
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            m.setVelocityPIDFCoefficients(VELOCITY_P, VELOCITY_I, VELOCITY_D, VELOCITY_F);
        }
        left.setDirection(LEFT_DIRECTION);
        right.setDirection(RIGHT_DIRECTION);
        indicator = hardwareMap.tryGet(Servo.class, "indicator");   // missing light: the shooter still works
    }

    /** Call every loop, before {@link #readyToFeed}: the indicator is green while at speed, off otherwise. */
    public void update() {
        feedReady = feedReady(feedReady, getRpm(), targetRpm);
        if (indicator != null) indicator.setPosition(atSpeed() ? INDICATOR_GREEN : INDICATOR_OFF);
    }

    /** Spin to {@code rpm}, or coast to a stop for 0. */
    public void setRpm(double rpm) {
        targetRpm = Math.max(0, rpm);
        if (targetRpm == 0) {
            left.setPower(0);
            right.setPower(0);
            return;
        }
        double ticksPerSec = targetRpm * COUNTS_PER_REV / 60.0;
        left.setVelocity(ticksPerSec);
        right.setVelocity(ticksPerSec);
    }

    /** {@code rpm} moved by {@code steps} of {@link #RPM_STEP}, kept within the driver's limits. */
    public static double stepRpm(double rpm, int steps) {
        return Math.max(MIN_SHOT_RPM, Math.min(MAX_SHOT_RPM, rpm + steps * RPM_STEP));
    }

    public double getRpm() {
        return left.getVelocity() * 60.0 / COUNTS_PER_REV;
    }

    public boolean atSpeed() {
        return isAtSpeed(getRpm(), targetRpm);
    }

    /** The feed may run: true from at speed until a shot slows the flywheel. Unlike {@link #atSpeed}, ignores wobble. */
    public boolean readyToFeed() {
        return feedReady;
    }

    static boolean feedReady(boolean wasReady, double rpm, double target) {
        return isAtSpeed(rpm, target) || (wasReady && target > 0 && rpm >= SHOT_FRACTION * target);
    }

    public static final String LOG_HEADER = "fly_target,fly_left_rpm,fly_right_rpm,fly_left_amps,fly_right_amps,fly_ready";

    /** One {@link #LOG_HEADER} row. Reads both motor currents, which costs a few ms: for tests, not matches. */
    public String logRow() {
        return formatLogRow(targetRpm, getRpm(), right.getVelocity() * 60.0 / COUNTS_PER_REV,
                left.getCurrent(CurrentUnit.AMPS), right.getCurrent(CurrentUnit.AMPS));
    }

    static String formatLogRow(double target, double leftRpm, double rightRpm, double leftAmps, double rightAmps) {
        return String.format(Locale.US, "%.0f,%.0f,%.0f,%.2f,%.2f,%d", target, leftRpm, rightRpm, leftAmps, rightAmps,
                isAtSpeed(leftRpm, target) ? 1 : 0);
    }

    static boolean isAtSpeed(double rpm, double target) {
        return target > 0 && rpm >= READY_FRACTION * target;
    }
}
