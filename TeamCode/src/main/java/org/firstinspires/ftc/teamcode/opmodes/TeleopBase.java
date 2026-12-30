package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.config.Alliance;
import org.firstinspires.ftc.teamcode.robot.Battery;
import org.firstinspires.ftc.teamcode.robot.CsvLog;
import org.firstinspires.ftc.teamcode.robot.RobotOpMode;
import org.firstinspires.ftc.teamcode.subsystems.DriveUtils;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.Wedge;

import java.util.Locale;

/**
 * TeleOp shared by both alliances; each alliance is a thin subclass.
 * <p>
 * gamepad1: left stick translates (field-centric), right stick X rotates.
 * "Field" forward is the direction the robot faced at INIT, since the start
 * pose is (0, 0, 0) until auto hands its final pose over.
 * <p>
 * gamepad1: right trigger intakes (the mouth stops at 4 balls, reverses out of jams), left trigger
 * spits out. Right bumper feeds: hold it for the whole kicker sequence (about 1.25 s); releasing it after that
 * sets the ball count to 0. Each ball waits for the flywheel to be at speed, so feed does nothing with it off.
 * <p>
 * gamepad2: right bumper toggles the flywheel (off at start, {@link #START_RPM} when on). Dpad right/left
 * changes its speed by 50 RPM, running or not. Dpad up/down corrects the ball count. Hold left bumper for the FLOWER wedge down; releasing it stows it, so back out of
 * the FLOWER first. Right stick X nudges the turret by hand. Otherwise the turret
 * auto-aims at our HIVE's upward CELL whenever the Limelight sees its tags,
 * and holds still when it doesn't.
 * <p>
 * Releasing the drive sticks holds the current pose rather than coasting, which
 * matters in BIOBUZZ: TELEOP has no protected zones and the manual calls the
 * game "highly interactive". Telemetry shows HOLD or MANUAL so the drivers can
 * see which is active.
 */
public abstract class TeleopBase extends RobotOpMode {

    /**
     * Speed below which a stickless robot latches its pose instead of coasting
     * (inches/sec). Pedro's own default is 0.2. Raise it if the robot creeps
     * before grabbing hold; lower it if it latches while still sliding.
     */
    protected static final double HOLD_VELOCITY_THRESHOLD = 0.2;

    /**
     * Power below which {@link ManualDrive#driveOrHold} treats the sticks as
     * released. Zero on purpose: {@link DriveUtils} already deadzones to exactly
     * 0, so any non-zero power here is real driver intent. Pedro's 0.1 default
     * assumes raw sticks and would swallow everything under ~38% deflection
     * once our square curve has been applied.
     */
    private static final double HOLD_INPUT_THRESHOLD = 0.0;

    /** Servo units per loop at full gamepad2 stick: ~1.1 deg of turret, ~55 deg/s at 50 Hz. */
    private static final double MANUAL_TURRET_STEP = 0.01;

    /** Trigger pull that counts as pressed. */
    private static final double TRIGGER_ON = 0.5;

    /** Flywheel speed at the start of TeleOp. Separate from {@link AutoBase#SHOT_RPM}, which AUTO uses. */
    private static final double START_RPM = 3100;

    /** Saves an intake and flywheel log every run ({@link CsvLog}). Set to false for competition: it slows the loop a little. */
    private static final boolean LOG_INTAKE = true;

    protected LimelightSubsystem limelight;
    protected TurretSubsystem turret;
    protected Intake intake;
    protected Shooter shooter;
    protected Wedge wedge;
    private boolean lastUp, lastDown, lastFlywheel, flywheelOn, lastFaster, lastSlower;
    private double shotRpm = START_RPM;
    private CsvLog log;

    protected TeleopBase(Alliance alliance) {
        super(alliance);
    }

    @Override
    public void init() {
        initSubsystems();
        limelight = new LimelightSubsystem(hardwareMap, alliance);
        turret = new TurretSubsystem(hardwareMap);
        intake = new Intake(hardwareMap, 0);   // no hand-off from AUTO yet: fix with gamepad2 dpad
        shooter = new Shooter(hardwareMap);    // first command in loop(), on the drivers' toggle
        wedge = new Wedge(hardwareMap);
        follower.setPose(startingPose());
        // Nothing moves in INIT: G403 forbids powered movement before TELEOP.
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Battery", battery.initStatus());
        telemetry.addData("Limelight", limelight.isConnected()
                ? "OK" : "NOT FOUND (" + limelight.getInitError() + ") - driving still works");
        telemetry.update();
    }

    /** Override for a real start pose. Default is the origin, for practice. */
    protected Pose startingPose() {
        return Pose.zero();
    }

    @Override
    public void start() {
        turret.center();   // first servo command, deliberately not in init()
        intake.start();    // gate and kicker too
        wedge.setDown(false);   // hold it stowed
        if (LOG_INTAKE) log = new CsvLog("intake", Intake.LOG_HEADER + "," + Shooter.LOG_HEADER + ",feed,"
                + Battery.LOG_HEADER);
    }

    @Override
    public void loop() {
        limelight.update();
        aimTurret();
        runFlywheel();
        shooter.update();   // indicator light: green = at speed, safe to feed
        runIntake();
        battery.update(getRuntime());
        wedge.setDown(gamepad2.left_bumper);   // hold = down, release = stowed
        if (log != null) {
            log.line(intake.logRow(getRuntime()) + "," + shooter.logRow() + "," + (gamepad1.right_bumper ? 1 : 0)
                    + "," + battery.logRow());
            telemetry.addData("Log", log.status());
        }

        // driveOrHold latches the current pose when the sticks are released and
        // the robot has stopped, so defenders can't shove us off our spot. It
        // sets Mode.HOLD once, not every loop, and any stick input resumes
        // manual drive.
        ManualDrive.driveOrHold(
                follower, drivePowers(), HOLD_INPUT_THRESHOLD, HOLD_VELOCITY_THRESHOLD);
        follower.update();

        telemetry.addData("Alliance", alliance);
        telemetry.addData("Pose", follower.pose());
        telemetry.addData("Mode", follower.holding() ? "HOLD" : "MANUAL");
        telemetry.addData("Target CELL tags", limelight.getTargetTags());
        telemetry.addData("tx", String.format(Locale.US, "%.1f deg", limelight.getTxDegrees()));
        telemetry.addData("Turret", String.format(Locale.US, "%.1f deg %s",
                turret.getAngleDeg(), turret.isLockedOn() ? "LOCKED" : ""));
        telemetry.addData("Flywheel", String.format(Locale.US, "%s, set %.0f rpm, now %.0f %s",
                flywheelOn ? "ON" : "OFF", shotRpm, shooter.getRpm(), shooter.atSpeed() ? "READY" : ""));
        telemetry.addData("Battery", battery.status());
        telemetry.addData("Gate", intake.isGateOpen() ? "OPEN" : "CLOSED");
        telemetry.addData("Wedge", !wedge.isConnected() ? "NOT FOUND" : gamepad2.left_bumper ? "DOWN" : "stowed");
        telemetry.addData("Intake", intake.state() + (intake.hasSensor() ? " balls " + intake.count() : " (no sensor)"));
        telemetry.update();
    }

    /** gamepad2 right bumper toggles the flywheel; dpad right/left changes its speed one step per press. */
    private void runFlywheel() {
        if (gamepad2.right_bumper && !lastFlywheel) {
            flywheelOn = !flywheelOn;
            shooter.setRpm(flywheelOn ? shotRpm : 0);
        }
        lastFlywheel = gamepad2.right_bumper;

        int steps = (gamepad2.dpad_right && !lastFaster ? 1 : 0) - (gamepad2.dpad_left && !lastSlower ? 1 : 0);
        lastFaster = gamepad2.dpad_right;
        lastSlower = gamepad2.dpad_left;
        if (steps == 0) return;
        shotRpm = Shooter.stepRpm(shotRpm, steps);
        if (flywheelOn) shooter.setRpm(shotRpm);
    }

    @Override
    public void stop() {
        shooter.setRpm(0);
        if (log != null) log.close();
    }

    /** gamepad1 RT intakes, LT spits out, right bumper feeds the shooter; gamepad2 dpad up/down corrects the ball count. */
    private void runIntake() {
        if (gamepad2.dpad_up && !lastUp) intake.setCount(intake.count() + 1);
        if (gamepad2.dpad_down && !lastDown) intake.setCount(intake.count() - 1);
        lastUp = gamepad2.dpad_up;
        lastDown = gamepad2.dpad_down;
        intake.update(getRuntime(),
                gamepad1.right_trigger > TRIGGER_ON, gamepad1.left_trigger > TRIGGER_ON,
                gamepad1.right_bumper, shooter.readyToFeed());
    }

    /** Driver override on gamepad2 right stick X; auto-aim otherwise. */
    private void aimTurret() {
        double manual = DriveUtils.applyDeadzone(gamepad2.right_stick_x);
        if (manual != 0) {
            // Stick right turns the turret the same way as positive tx (right of center).
            turret.setPosition(turret.getPosition() - manual * MANUAL_TURRET_STEP);
        } else {
            turret.aimAtTarget(limelight.getTxDegrees(), limelight.hasTarget());
        }
    }

    private DrivePowers drivePowers() {
        double[] xy = DriveUtils.applyRadialDeadzone(
                -gamepad1.left_stick_y, -gamepad1.left_stick_x, DriveUtils.DEFAULT_DEADBAND);
        double forward = DriveUtils.squareCurve(xy[0]);
        double strafe = DriveUtils.squareCurve(xy[1]);
        double turn = DriveUtils.squareCurve(DriveUtils.applyDeadzone(-gamepad1.right_stick_x));
        return ManualDrive.fieldCentric(forward, strafe, turn, follower.pose().heading());
    }
}
