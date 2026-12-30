package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.config.Alliance;
import org.firstinspires.ftc.teamcode.robot.RobotOpMode;
import org.firstinspires.ftc.teamcode.subsystems.BallCounter;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RampControl;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.Wedge;

import java.util.Locale;

/**
 * AUTO shared by both alliances: fire the 4 pre-loads into the upward CELL (it
 * starts with 3 NECTAR, so this should TIP it), pull the 4 POLLEN out of a
 * FLOWER with the wedge, fire them at the new upward CELL, then PARK.
 * <p>
 * Poses are written once in BLUE (Pedro Visualizer frame: inches, 141.5 in
 * field, x left to right and y away from the audience) and rotated for RED by
 * {@link Alliance#pose(Pose)}. <b>Every pose and time here is a guess until the
 * robot runs</b>; the ones marked MEASURE need the real field.
 * <p>
 * Never run on a robot.
 */
public abstract class AutoBase extends RobotOpMode {

    /** Half the 18 in robot, for keeping poses on our side and off walls. */
    static final double HALF_ROBOT = 9.0;

    /** Blue's starting upward CELL (the rear one, tags 42-45), centre in plan. */
    static final double CELL_X = Alliance.FIELD_SIZE / 2 + 12.75;  // HIVE centres 25.5 in apart
    static final double CELL_Y = Alliance.FIELD_SIZE / 2 + 9.42;   // CELLs 18.84 in apart
    /** The same HIVE's other (audience) CELL, which comes up after the first TIP. */
    static final double CELL_Y_AUDIENCE = Alliance.FIELD_SIZE / 2 - 9.42;

    /** {@link LimelightSubsystem#getTargetCell()} index of the CELL that starts up (both alliances), and the other. */
    static final int START_UP_CELL = 1;
    static final int START_DOWN_CELL = 0;
    /** The other CELL must stay on top this long to count as TIPPED (the HIVE swing is damped). Guess: MEASURE. */
    static final double TIP_SETTLE_SEC = 0.5;
    /** Most we wait at SHOOT for the TIP after the first volley. Guess: MEASURE (~3.5 s swing). */
    static final double TIP_WAIT_SEC = 3.0;

    /** Against the rear wall on tile D6, facing the audience. MEASURE: keep clear of the rear FLOWER (G304.D). */
    static final Pose START = blue(84, Alliance.FIELD_SIZE - HALF_ROBOT, 270);
    /** The raised CELL's opening is this far outward (toward its end wall) from the CELL's middle. From CAD: MEASURE. */
    static final double OPENING_OUT = 6.5;
    /**
     * 46 in from the opening, the range tested on the robot, but 45 deg to the side: the HIVE Shot Planner (Raptoria
     * 25068) says fewer balls bounce back out from there than straight on. The 45 deg shot itself is not tested.
     */
    static final Pose SHOOT = aimedAt(116, 119.2, CELL_Y + OPENING_OUT);
    /** SHOOT reflected across the HIVE, for the audience CELL once the HIVE has TIPPED. */
    static final Pose SHOOT_AUDIENCE = aimedAt(116, Alliance.FIELD_SIZE - 119.2, CELL_Y_AUDIENCE - OPENING_OUT);
    /** MEASURE: the Blue FLOWER on the right wall; wedge stowed, about 8 in short of it. */
    static final Pose FLOWER_APPROACH = blue(119, 94.3, 0);
    /** MEASURE: robot pose with the wedge tongue under the FLOWER's bottom ball. */
    static final Pose FLOWER = blue(127, 94.3, 0);
    /** Tile F2 LOADING ZONE: 6 in into the 11 in zone, 5 in off the wall (Q21: touching the wall loses LEAVE). */
    static final Pose PARK = blue(Alliance.FIELD_SIZE - 5 - HALF_ROBOT, 35.4, 90);

    /** 12 of 12 went in from 46 in straight on, 2026-12-28 (3000: 9 of 16). Only right for SHOOT's range. */
    static final double SHOT_RPM = 3100;
    /**
     * Time-based until the column ball counter exists. Must cover two kicks
     * ({@link RampControl#volleyDone}) and end with the kicker commanded down, and outlast the slowest ball 4: 2.35 s in
     * the robot logs of 2026-12-26, plus 0.25 s for the slow start. AutoBaseTest checks both.
     */
    static final double FIRE_SEC = 3.3;
    static final double WEDGE_DROP_SEC = 0.5;
    static final double PULL_SEC = 1.5;
    /** Raise the wedge after this long even if the robot hasn't finished backing out of the FLOWER. Guess. */
    static final double BACK_OFF_SEC = 1.5;
    /** Fire anyway if the turret hasn't locked on by then (e.g. no Limelight). */
    static final double AIM_TIMEOUT_SEC = 1.0;
    /** Give up whatever we're doing and PARK; AUTO is 30 s. */
    static final double PARK_BY_SEC = 25.0;
    /**
     * A drive gets this long plus its distance at this speed before it counts as blocked: Pedro's own timeout only starts
     * at the end of the path. Tuned top speeds are 54-65 in/s. Guesses: shorten them once AUTO has run.
     */
    static final double DRIVE_EXTRA_SEC = 2.0;
    static final double DRIVE_SLOW_IN_PER_SEC = 25.0;
    /** A blocked drive to SHOOT still fires from this close. The planner gives 90% or more at 2 in off. Guess. */
    static final double SHOOT_NEAR_IN = 3.0;

    enum Step { DRIVE_TO_SHOOT, AIM, FIRE, TIP_CHECK, DRIVE_TO_FLOWER, DROP_WEDGE, PULL_FLOWER, BACK_OFF, PARK, DONE }

    private Shooter shooter;
    private Intake intake;
    private boolean wantIntake = false;
    private boolean wantFeed = false;
    private TurretSubsystem turret;
    private Wedge wedge;
    private LimelightSubsystem limelight;

    private Step step;
    private double stepStart;
    /** Where the current drive ends (already rotated for RED) and how long it may take. */
    private Pose driveTarget;
    private double driveLimit;
    private String blockedDrives = "";
    private int volleys = 0;
    private final TipWatch tipWatch = new TipWatch();

    protected AutoBase(Alliance alliance) {
        super(alliance);
    }

    @Override
    public void init() {
        initSubsystems();
        shooter = new Shooter(hardwareMap);
        intake = new Intake(hardwareMap, BallCounter.LIMIT);   // starts with 4 pre-loads
        turret = new TurretSubsystem(hardwareMap);
        wedge = new Wedge(hardwareMap);
        limelight = new LimelightSubsystem(hardwareMap, alliance);
        follower.setPose(alliance.pose(START));
        // Nothing moves in INIT (G304: motionless after INIT).
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Battery", battery.initStatus());
        telemetry.addData("Wedge", wedge.isConnected() ? "OK" : "NOT FOUND");
        telemetry.addData("Limelight", limelight.isConnected()
                ? "OK" : "NOT FOUND (" + limelight.getInitError() + ") - will fire unaimed");
        telemetry.update();
    }

    @Override
    public void start() {
        resetRuntime();
        turret.center();
        intake.start();
        setWedge(false);   // hold it stowed
        shooter.setRpm(SHOT_RPM);
        driveTo(SHOOT, Step.DRIVE_TO_SHOOT);
    }

    @Override
    public void loop() {
        limelight.update();
        tipWatch.update(limelight.getTargetCell(), getRuntime());
        turret.aimAtTarget(limelight.getTxDegrees(), limelight.hasTarget());
        // BACK_OFF finishes first: it gets the wedge out of the FLOWER, then this parks.
        if (getRuntime() > PARK_BY_SEC && step != Step.BACK_OFF && step.ordinal() < Step.PARK.ordinal()) park();
        runStep(getRuntime() - stepStart);
        shooter.update();   // indicator light, readyToFeed
        intake.update(getRuntime(), wantIntake, false, wantFeed, shooter.readyToFeed());
        follower.update();
        battery.update(getRuntime());

        telemetry.addData("Step", step);
        telemetry.addData("Volleys", volleys);
        telemetry.addData("HIVE", (tipWatch.tipped() ? "TIPPED" : "not tipped") + ", top CELL " + limelight.getTargetTags());
        telemetry.addData("Pose", follower.pose());
        telemetry.addData("Blocked drives", blockedDrives.isEmpty() ? "none" : blockedDrives);
        telemetry.addData("Flywheel", String.format(Locale.US, "%.0f / %.0f rpm %s",
                shooter.getRpm(), SHOT_RPM, shooter.atSpeed() ? "READY" : ""));
        telemetry.addData("Battery", battery.status());
        telemetry.addData("Turret", turret.isLockedOn() ? "LOCKED" : "searching");
        telemetry.addData("Intake", intake.state() + (intake.hasSensor() ? " balls " + intake.count() : " (no sensor)"));
        telemetry.update();
    }

    private void runStep(double t) {
        boolean arrived = !follower.following();
        boolean blocked = !arrived && t > driveLimit;   // only means something while driving
        switch (step) {
            case DRIVE_TO_SHOOT:
                Step next = afterShootDrive(arrived, t, driveLimit, inchesToTarget());
                if (blocked) noteBlocked();
                if (next == Step.PARK) park();
                if (next == Step.AIM) {
                    if (blocked) follower.hold(follower.pose());   // stop pushing, or the robot moves while it fires
                    enter(Step.AIM);
                }
                break;
            case AIM:
                if (shooter.atSpeed() && (turret.isLockedOn() || t > AIM_TIMEOUT_SEC)) {
                    setFeed(true);
                    enter(Step.FIRE);
                }
                break;
            case FIRE:
                // A slow flywheel pauses the volley, so wait for it too; the forced PARK caps the wait.
                if (t < FIRE_SEC || !intake.volleyDone()) break;
                setFeed(false);
                intake.setCount(0);   // time-based volley: assume it emptied
                volleys++;
                // The robot now holds 0, so the wedge may tip a full stack in (G407, TU05).
                if (volleys == 1) enter(Step.TIP_CHECK);
                else park();
                break;
            case TIP_CHECK:
                // Stay where the camera can see both CELLs until the TIP settles (or we give up waiting).
                if (tipWatch.tipped() || t > TIP_WAIT_SEC) driveTo(FLOWER_APPROACH, Step.DRIVE_TO_FLOWER);
                break;
            case DRIVE_TO_FLOWER:
                if (arrived) {
                    setWedge(true);
                    setIntake(true);
                    enter(Step.DROP_WEDGE);
                } else if (blocked) {
                    noteBlocked();
                    park();   // no balls left, so there is nothing else to do without the FLOWER
                }
                break;
            case DROP_WEDGE:
                if (t > WEDGE_DROP_SEC) driveTo(FLOWER, Step.PULL_FLOWER);
                break;
            case PULL_FLOWER:
                // Touching the FLOWER can stop the robot just short, so time counts as arriving.
                if (blocked) noteBlocked();
                if (blocked || (arrived && t > PULL_SEC)) backOff();
                break;
            case BACK_OFF:
                if (arrived || t > BACK_OFF_SEC) {
                    setWedge(false);
                    setIntake(false);
                    // The wedge tips 4 in touching, which the mouth sensor can't split.
                    intake.setCount(BallCounter.LIMIT);
                    // TIPPED: the audience CELL is up now, so shoot it from its own side.
                    driveTo(tipWatch.shootAudienceSide() ? SHOOT_AUDIENCE : SHOOT, Step.DRIVE_TO_SHOOT);
                }
                break;
            case PARK:
                if (arrived) enter(Step.DONE);
                break;
            case DONE:
                break;
        }
    }

    /** Back out with the wedge still down: raising it under the FLOWER would hit the FLOWER. */
    private void backOff() {
        driveTo(FLOWER_APPROACH, Step.BACK_OFF);
    }

    private void park() {
        if (step == Step.PULL_FLOWER) {
            backOff();
            return;
        }
        setFeed(false);
        setIntake(false);
        setWedge(false);
        shooter.setRpm(0);
        driveTo(PARK, Step.PARK);
    }

    private void driveTo(Pose bluePose, Step next) {
        driveTarget = alliance.pose(bluePose);
        driveLimit = driveLimitSec(inchesToTarget());
        follower.follow(Paths.line(follower.pose(), driveTarget));
        enter(next);
    }

    private double inchesToTarget() {
        Pose p = follower.pose();
        return Math.hypot(driveTarget.x() - p.x(), driveTarget.y() - p.y());
    }

    private void noteBlocked() {
        blockedDrives += (blockedDrives.isEmpty() ? "" : ", ") + step;
    }

    /** Longest a drive of this length may take before we call it blocked. */
    static double driveLimitSec(double inches) {
        return DRIVE_EXTRA_SEC + inches / DRIVE_SLOW_IN_PER_SEC;
    }

    /** What follows the drive to SHOOT: keep driving, fire, or PARK if we ran out of time too far away to score. */
    static Step afterShootDrive(boolean arrived, double t, double limitSec, double inchesOff) {
        if (arrived) return Step.AIM;
        if (t <= limitSec) return Step.DRIVE_TO_SHOOT;
        return inchesOff <= SHOOT_NEAR_IN ? Step.AIM : Step.PARK;
    }

    private void enter(Step next) {
        step = next;
        stepStart = getRuntime();
    }

    /** Run the ramp into the flywheel: opens the gate, then pulses the kicker ({@link RampControl#kickerUp}). */
    protected void setFeed(boolean on) {
        wantFeed = on;
    }

    /** Intake mouth; stops at 4 balls and reverses out of jams ({@link Intake}). */
    protected void setIntake(boolean on) {
        wantIntake = on;
    }

    /** FLOWER wedge, down = true ({@link Wedge}). */
    protected void setWedge(boolean down) {
        wedge.setDown(down);
    }

    static Pose blue(double x, double y, double headingDeg) {
        return new Pose(x, y, Math.toRadians(headingDeg));
    }

    /** A pose at (x, y) with the robot's front pointing at (CELL_X, targetY). */
    static Pose aimedAt(double x, double y, double targetY) {
        return new Pose(x, y, Math.atan2(targetY - y, CELL_X - x));
    }

    /**
     * Tells from the Limelight whether our HIVE has TIPPED: the CELL that started down must stay
     * the higher one for {@link #TIP_SETTLE_SEC}. Frames with no tags (-1) keep the timer running,
     * since the swing can take the tags out of view.
     */
    static final class TipWatch {
        private double downCellTopSince = -1;
        private boolean tipped = false;
        private int lastSeen = -1;

        void update(int topCell, double now) {
            if (topCell >= 0) lastSeen = topCell;
            if (topCell == START_UP_CELL) downCellTopSince = -1;
            if (topCell != START_DOWN_CELL || tipped) return;
            if (downCellTopSince < 0) downCellTopSince = now;
            if (now - downCellTopSince >= TIP_SETTLE_SEC) tipped = true;
        }

        boolean tipped() { return tipped; }

        /** Only a starting CELL seen still on top says no TIP; with no tags we trust the 3 + 3 calibration. */
        boolean shootAudienceSide() { return tipped || lastSeen != START_UP_CELL; }
    }
}
