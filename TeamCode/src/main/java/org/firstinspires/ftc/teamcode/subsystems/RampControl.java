package org.firstinspires.ftc.teamcode.subsystems;

/**
 * Ramp motor, pinch gate and kicker logic with no SDK types. Feeding beats out and opens the gate for as
 * long as it is held.
 * <p>
 * <b>Loading 4</b> (robot, 2026-12-24): all 4 balls fit below the gate's finger, so the gate stays closed while loading
 * and no ball is near the flywheel. Ball 4 rests at the mouth sensor, squeezed by the front roller and just short of
 * the first ramp roller, so the front roller has to push it into the ramp ({@link #mouthFeeds}). The ramp
 * runs only until the newest ball is seated ({@link #seatClock}), then waits for the next.
 * <p>
 * <b>Kicker sequence</b> (spec: it "pushes the last ball up into the flywheel, then drops back below the
 * ball path"): DOWN for the first {@link #KICK_DELAY_SEC} of a held feed while the open gate and the ramp
 * deliver balls 1-3, UP for {@link #KICK_PULSE_SEC}, then DOWN again. While feed stays held it kicks again every
 * {@link #KICK_PERIOD_SEC}, for a ball 4 that arrives after a kick. Raising it any earlier lifts ball 2 under ball 1 and
 * blocks ball 3 (final review C1).
 * <p>
 * <b>Slow start:</b> the ramp feeds at {@link #SOFT_FEED_POWER} for {@link #SOFT_FEED_SEC}, so the flywheel can recover
 * between balls 1 and 2.
 */
public final class RampControl {
    static final double FEED_POWER = 1.0;
    /**
     * TUNE ON THE ROBOT: ramp power at the start of a feed. At full power ball 2 left 0.08-0.10 s after ball 1, before the
     * flywheel recovered (0.2-0.3 s), and flew 7-11% slower (video and logs, 2026-12-27). Lower spaces them more; too
     * low and the ramp stalls under 4 balls.
     */
    static final double SOFT_FEED_POWER = 0.6;
    /** TUNE ON THE ROBOT: feed clock spent at {@link #SOFT_FEED_POWER}, meant to last until balls 1 and 2 have left. */
    static final double SOFT_FEED_SEC = 0.6;
    static final double OUT_POWER = -1.0;
    static final double IN_POWER = 1.0;

    /**
     * PLACEHOLDER, time it on the robot. The last ball (ball 4) waits at the mouth, near s 32 of the CAD path (it was
     * s 105, and this 0.6, while ball 1 waited above the gate). The kicker picks it up at
     * z 234.3, s ≈ 295, so it travels about 263 mm. The Gecko surface runs 1.93 m/s (1150 rpm on 1:1 miters,
     * r 16; CAD 2026-12-08, was 1.57 on the 312); a ball rolling on the far wall moves its centre at half that,
     * 0.96 m/s, so about 0.27 s. Add about 0.08 s
     * for the gate's 19° (Torque servo, about 0.25 s per 60°), then double the lot for Gecko slip and motor load:
     * 0.75 at full power. The slow start costs about {@link #SOFT_FEED_SEC} x (1 - {@link #SOFT_FEED_POWER}) = 0.24 more.
     */
    public static final double KICK_DELAY_SEC = 1.0;
    /**
     * PLACEHOLDER. The 95° swing takes about 0.4 s on the Torque servo (0.25 s per 60°, no load), plus 0.1 s
     * at UP for the flywheel to grab the ball. Lowering takes another 0.4 s after this ends.
     */
    public static final double KICK_PULSE_SEC = 0.5;
    /**
     * TUNE ON THE ROBOT: start of one kick to the start of the next while feed is held. A late ball 4 sat by the kicker for over
     * 3 s after the only kick (robot log 2026-12-27 18:58:54). The arm needs about 0.4 s to drop, so this leaves about
     * 0.3 s with the path clear for a ball to climb in.
     */
    public static final double KICK_PERIOD_SEC = 1.2;

    /**
     * TUNE ON THE ROBOT: ramp time to carry ball 1..4 (index = ball count) to its place under the closed gate. Balls 1-3
     * count from clearing the sensor, about 208 / 134 / 61 mm on. The ramp coasts another 40-70 mm after power-off, and
     * each later ball's run also lifts the ones above it. Ball 4 gets no ramp: it stops short of the first roller, so
     * 0.25 s there only drove balls 1-3 into the finger at 4 A (robot logs 2026-12-26; free running is 2 A).
     * Too long and ball 1 gets past the finger; too short and a gap leaves no room for ball 4.
     */
    static final double[] SEAT_SEC = {0, 0.15, 0.08, 0.04, 0};

    /**
     * Ramp motor current that means it is pushing a full column into the gate's finger, once it has run
     * {@link #SPIN_UP_SEC} (starting up also draws 3-4 A) and for {@link #PUSH_HOLD_SEC}. Was 3.0 A on one reading; on the V5
     * floor one ball draws up to 3.4 A (3.6 with the belt too tight), which set the count to 3-4 (robot logs 2026-12-29/30).
     * A full column draws 3.5-4.4 for two or more readings. Recheck if the ramp drive, floor or belt tension changes.
     */
    static final double PUSH_AMPS = 3.5;
    /** The current must stay that high this long: two readings of a logging loop (about 0.04 s). One ball only spikes. */
    static final double PUSH_HOLD_SEC = 0.03;
    static final double SPIN_UP_SEC = 0.12;

    private RampControl() { }

    /** {@code feedSec} is the feed clock ({@link #feedClock}); it only matters while feeding. */
    public static double power(boolean wantIn, boolean wantOut, boolean feed, boolean seated, double feedSec) {
        if (feed) return feedSec < SOFT_FEED_SEC ? SOFT_FEED_POWER : FEED_POWER;
        if (wantOut) return OUT_POWER;
        if (wantIn && !seated) return IN_POWER;
        return 0;
    }

    /** Open only to feed and to spit out: all 4 balls wait below it. */
    public static boolean gateOpen(boolean feed, boolean wantOut) {
        return feed || wantOut;
    }

    /**
     * Seconds the ramp has driven up since the newest ball cleared the sensor. A ball at the sensor restarts it, except
     * once full: ball 4 rests there, so only its arrival ({@code newBall}) does. A 5th ball never restarts it.
     */
    public static double seatClock(double clock, double dt, boolean ballAtSensor, boolean newBall, int count,
                                   double rampPower) {
        if (count <= 0 || (ballAtSensor && count < BallCounter.LIMIT)) return 0;
        if (newBall && count == BallCounter.LIMIT) return 0;
        return rampPower > 0 ? clock + dt : clock;
    }

    /** Seconds the ramp has driven up without stopping, not counting feeds (their gate is open). For {@link #pushing}. */
    public static double runClock(double clock, double dt, double rampPower, boolean feeding) {
        return rampPower > 0 && !feeding ? clock + dt : 0;
    }

    /** Seconds the current has stayed at {@link #PUSH_AMPS} or more; 0 on its first high reading, -1 when it isn't. */
    public static double pushClock(double clock, double dt, double runClock, double amps) {
        if (runClock < SPIN_UP_SEC || amps < PUSH_AMPS) return -1;
        return clock < 0 ? 0 : clock + dt;
    }

    /** The ramp is shoving the balls into the finger: stop it, whatever the count says. */
    public static boolean pushing(double pushClock) {
        return pushClock >= PUSH_HOLD_SEC;
    }

    /**
     * The count to use once {@link #pushing}: the column reaches from the finger down to a ball at the sensor (4), or to
     * just above it (3). Touching balls can pass the sensor as one, so the count may be low. One counted ball stays 1: it
     * can't fill the ramp, and if more are aboard the next ball's push corrects it.
     */
    public static int countWhenPushing(int count, boolean ballAtSensor) {
        if (count == 1) return count;
        return Math.max(count, ballAtSensor ? BallCounter.LIMIT : BallCounter.LIMIT - 1);
    }

    /** The newest ball is in its place, so the ramp waits for the next one. Never true when empty. */
    public static boolean seated(double seatClock, int count) {
        return count > 0 && seatClock >= SEAT_SEC[Math.min(count, BallCounter.LIMIT)];
    }

    /**
     * Next value of the feed clock, which {@link #kickerUp} and {@link #volleyDone} read. It runs only while
     * feed is held, and before the kick only while the flywheel is at speed, so a slow flywheel pauses the
     * volley instead of launching the next ball short. A started kick finishes: dropping the arm mid-swing
     * would only drop the last ball back.
     */
    public static double feedClock(double clock, double dt, boolean feed, boolean ready) {
        if (!feed) return 0;
        return ready || clock >= KICK_DELAY_SEC ? clock + dt : clock;
    }

    /** Whether the gate and ramp feed balls now: same rule as {@link #feedClock}. */
    public static boolean feeding(boolean feed, boolean ready, double clock) {
        return feed && (ready || clock >= KICK_DELAY_SEC);
    }

    /**
     * Whether the front roller runs in during a feed: ball 4 isn't in reach of the ramp yet. It stops at the kick,
     * by when ball 4 is long gone, so it doesn't pull in more than it must.
     */
    public static boolean mouthFeeds(boolean feeding, double clock) {
        return feeding && clock < KICK_DELAY_SEC;
    }

    /** Up for {@link #KICK_PULSE_SEC} at the start of every kick period. {@code feedSec} is the feed clock ({@link #feedClock}). */
    public static boolean kickerUp(boolean feed, double feedSec) {
        double sinceFirstKick = feedSec - KICK_DELAY_SEC;
        return feed && sinceFirstKick >= 0 && sinceFirstKick % KICK_PERIOD_SEC < KICK_PULSE_SEC;
    }

    /** A feed held this long has kicked twice, so even a late ball 4 should be gone. */
    public static boolean volleyDone(double heldSec) {
        return heldSec >= KICK_DELAY_SEC + KICK_PERIOD_SEC + KICK_PULSE_SEC;
    }

    /**
     * Whether letting go of feed now sets the count to 0: from the start of the kick. Waiting for {@link #volleyDone}
     * left it at 4 on an empty robot, which stops the intake (robot logs 2026-12-26). A guess: a slow ball 4 may still
     * be aboard, and {@link #pushing} then corrects the count while loading. Flywheel dips can't count the shots: two
     * close together read as one.
     */
    public static boolean releaseEmpties(double feedSec) {
        return feedSec >= KICK_DELAY_SEC;
    }
}
