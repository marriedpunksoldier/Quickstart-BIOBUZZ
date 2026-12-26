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
 * deliver balls 1-3, UP for {@link #KICK_PULSE_SEC}, then DOWN again even if feed is still held. Raising it
 * any earlier lifts ball 2 under ball 1 and blocks ball 3 (final review C1).
 */
public final class RampControl {
    static final double FEED_POWER = 1.0;
    static final double OUT_POWER = -1.0;
    static final double IN_POWER = 1.0;

    /**
     * PLACEHOLDER, time it on the robot. The last ball (ball 4) waits at the mouth, near s 32 of the CAD path (it was
     * s 105, and this 0.6, while ball 1 waited above the gate). The kicker picks it up at
     * z 234.3, s ≈ 295, so it travels about 263 mm. The Gecko surface runs 1.93 m/s (1150 rpm on 1:1 miters,
     * r 16; CAD 2026-12-08, was 1.57 on the 312); a ball rolling on the far wall moves its centre at half that,
     * 0.96 m/s, so about 0.27 s. Add about 0.08 s
     * for the gate's 19° (Torque servo, about 0.25 s per 60°), then double the lot for Gecko slip and motor load.
     */
    public static final double KICK_DELAY_SEC = 0.75;
    /**
     * PLACEHOLDER. The 95° swing takes about 0.4 s on the Torque servo (0.25 s per 60°, no load), plus 0.1 s
     * at UP for the flywheel to grab the ball. Lowering takes another 0.4 s after this ends.
     */
    public static final double KICK_PULSE_SEC = 0.5;

    /**
     * TUNE ON THE ROBOT: ramp time to carry ball 1..4 (index = ball count) to its place under the closed gate. Balls 1-3
     * count from clearing the sensor, about 208 / 134 / 61 mm on. The ramp coasts another 40-70 mm after power-off, and
     * each later ball's run also lifts the ones above it. Ball 4 gets no ramp: it stops short of the first roller, so
     * 0.25 s there only drove balls 1-3 into the finger at 4 A (robot logs 2026-12-26; free running is 2 A).
     * Too long and ball 1 gets past the finger; too short and a gap leaves no room for ball 4.
     */
    static final double[] SEAT_SEC = {0, 0.15, 0.08, 0.04, 0};

    private RampControl() { }

    public static double power(boolean wantIn, boolean wantOut, boolean feed, boolean seated) {
        if (feed) return FEED_POWER;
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

    /** {@code feedSec} is the feed clock ({@link #feedClock}). */
    public static boolean kickerUp(boolean feed, double feedSec) {
        return feed && feedSec >= KICK_DELAY_SEC && feedSec < KICK_DELAY_SEC + KICK_PULSE_SEC;
    }

    /** A feed held this long ran the whole sequence, so the robot should be empty. */
    public static boolean volleyDone(double heldSec) {
        return heldSec >= KICK_DELAY_SEC + KICK_PULSE_SEC;
    }
}
