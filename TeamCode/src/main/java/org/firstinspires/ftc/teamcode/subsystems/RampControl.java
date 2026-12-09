package org.firstinspires.ftc.teamcode.subsystems;

/**
 * Ramp motor, pinch gate and kicker logic with no SDK types. The ramp keeps running when the
 * intake is full (the mouth spits, the ramp does not care), so there is deliberately no
 * {@code full} parameter. Feeding beats out and opens the gate for as long as it is held.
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
     * PLACEHOLDER, time it on the robot. The last ball (ball 4) queues about 3 pitches (3 × 72.4 mm) behind
     * ball 1 at the path end (s 322.5 of the CAD path), so it starts near s 105. The kicker picks it up at
     * z 234.3, s ≈ 295, so it travels about 190 mm. The Gecko surface runs 1.93 m/s (1150 rpm on 1:1 miters,
     * r 16; CAD 2026-12-08, was 1.57 on the 312); a ball rolling on the far wall moves its centre at half that,
     * 0.96 m/s, so about 0.2 s. Add about 0.06 s
     * for the gate's 15° (Torque servo, about 0.25 s per 60°), then double the lot for Gecko slip and motor load.
     */
    public static final double KICK_DELAY_SEC = 0.6;
    /**
     * PLACEHOLDER. The 95° swing takes about 0.4 s on the Torque servo (0.25 s per 60°, no load), plus 0.1 s
     * at UP for the flywheel to grab the ball. Lowering takes another 0.4 s after this ends.
     */
    public static final double KICK_PULSE_SEC = 0.5;

    private RampControl() { }

    public static double power(boolean wantIn, boolean wantOut, boolean feed) {
        if (feed) return FEED_POWER;
        if (wantOut) return OUT_POWER;
        if (wantIn) return IN_POWER;
        return 0;
    }

    public static boolean gateOpen(boolean feed) {
        return feed;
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

    /** {@code feedSec} is the feed clock ({@link #feedClock}). */
    public static boolean kickerUp(boolean feed, double feedSec) {
        return feed && feedSec >= KICK_DELAY_SEC && feedSec < KICK_DELAY_SEC + KICK_PULSE_SEC;
    }

    /** A feed held this long ran the whole sequence, so the robot should be empty. */
    public static boolean volleyDone(double heldSec) {
        return heldSec >= KICK_DELAY_SEC + KICK_PULSE_SEC;
    }
}
