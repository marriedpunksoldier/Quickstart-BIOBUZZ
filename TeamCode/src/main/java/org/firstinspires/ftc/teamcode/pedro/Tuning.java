package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;

/**
 * AutoTune procedures (http://192.168.43.1:10158 while connected to the robot).
 * Order per pedropathing.com/docs/pathing/tuning: Mecanum, Pinpoint, Foresight, Tests.
 * Paste each tuner's Java-tab output into {@link Constants}.
 */
public class Tuning {

    @Tuner
    public static Procedure mecanumTuner() {
        return new MecanumTuner();
    }

    @Tuner
    public static Procedure pinpointTuner() {
        // The drivetrain enables the AUTOMATIC offsets option (robot spins itself); without it only MANUAL runs.
        return new PinpointTuner(h -> new Mecanum(h, Constants.drivetrainConfig()));
    }

    @Tuner
    public static Procedure foresightTuner() {
        return new ForesightTuner(
                h -> new PinpointLocalizer(h, Constants.localizerConfig()),
                h -> new Mecanum(h, Constants.drivetrainConfig()));
    }

    @Tuner
    public static Procedure tests() {
        return new Tests(
                h -> new Mecanum(h, Constants.drivetrainConfig()),
                h -> new PinpointLocalizer(h, Constants.localizerConfig()),
                () -> new Foresight(Constants.foresightConfig()));
    }
}
