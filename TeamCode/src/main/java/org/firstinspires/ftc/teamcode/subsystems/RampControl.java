package org.firstinspires.ftc.teamcode.subsystems;

/**
 * Ramp motor, pinch gate and kicker logic with no SDK types. The ramp keeps running when the
 * intake is full (the mouth spits, the ramp does not care), so there is deliberately no
 * {@code full} parameter. Feeding beats out, and opens the gate and raises the kicker.
 */
public final class RampControl {
    static final double FEED_POWER = 1.0;
    static final double OUT_POWER = -1.0;
    static final double IN_POWER = 1.0;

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

    public static boolean kickerUp(boolean feed) {
        return feed;
    }
}
