package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * The FLOWER wedge servo ({@code wedge}, optional: without it everything else still runs).
 * <b>G403/G304:</b> it isn't commanded until the first {@link #setDown}, so call that from
 * {@code start()} or later, never from INIT.
 */
public class Wedge {

    /**
     * Measured on the robot with Servo Bench (2026-12-21). <b>Never command past them:</b> the printed hard
     * stops sit just beyond. Re-measure if the arm or servo hub is refitted.
     */
    public static final double DOWN = 0.12;
    public static final double STOWED = 0.55;

    private final Servo servo;

    public Wedge(HardwareMap hardwareMap) {
        servo = hardwareMap.tryGet(Servo.class, "wedge");
    }

    public void setDown(boolean down) {
        if (servo != null) servo.setPosition(down ? DOWN : STOWED);
    }

    public boolean isConnected() {
        return servo != null;
    }
}
