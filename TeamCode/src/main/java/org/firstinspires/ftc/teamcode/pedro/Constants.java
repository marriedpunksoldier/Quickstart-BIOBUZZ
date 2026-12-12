package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Follower wiring: mecanum drivetrain + goBILDA Pinpoint odometry + Foresight.
 * <p>
 * Tuned on the BIOBUZZ robot 2026-12-12 with Pedro AutoTune
 * (http://192.168.43.1:10158, procedures in {@link Tuning}). To re-tune, run the
 * procedure again and paste its Java-tab output into the body of the matching
 * method below (they are methods, not the docs' static fields).
 * <p>
 * Configs are methods, not static fields, so that the unit test can exercise
 * {@link #foresightConfig()} on a plain JVM without loading the Android-only
 * hardware classes the other two touch.
 */
public class Constants {

    /** ForesightTuner output, 2026-12-12 (after the mecanum wheels were moved to the right corners). */
    public static ForesightConfig foresightConfig() {
        return new ForesightConfig(c -> {
            Controller primaryTranslationalForward = Controller.proportional(0.16953310963758814);
            Controller secondaryTranslationalForward = Controller.proportional(0.06263795400296894);
            Controller primaryTranslationalLateral = Controller.proportional(0.3299111788980933);
            Controller secondaryTranslationalLateral = Controller.proportional(0.12189336521378996);

            c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
            c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

            c.coast.set(Controller.proportionalFeedforward(0.01595003193962216));
            c.brake.set(Controller.proportionalFeedforward(0.013557527148678836));

            c.headingFeedback.set(Controller.proportional(1.3389084620877763));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05418293913961503, 0.0022320656031847076));

            c.linearBrakeCoefficients.set(Matrix.diag(0.06919505285345424, 0.06559620768582632));
            c.quadraticBrakeCoefficients.set(Matrix.diag(0.001327660709948301, 0.001304071707205327));

            c.maxAchievableForwardVelocity.set(65.01877041959771);
            c.maxAchievableStrafeVelocity.set(54.07614859047992);
            c.naturalForwardDeceleration.set(44.79905887274053);
            c.naturalStrafeDeceleration.set(55.921853902199054);
        });
    }

    /** MecanumTuner output, 2026-12-12 (same as last season's wiring). */
    public static MecanumConfig drivetrainConfig() {
        return new MecanumConfig(c -> {
            c.frontLeftName.set("leftFront");
            c.backLeftName.set("leftRear");
            c.frontRightName.set("rightFront");
            c.backRightName.set("rightRear");
            c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
            c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
            c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
            c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
        });
    }

    /**
     * Pinpoint odometry. Pod type and directions from PinpointTuner 2026-12-12; the
     * Odometry Test passed. Offsets from the AUTOMATIC spin (Tuning must pass the
     * drivetrain, or only the by-hand MANUAL method is offered).
     */
    public static PinpointConfig localizerConfig() {
        return new PinpointConfig(c -> {
            c.name.set("pinpoint");
            c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            // PinpointTuner AUTOMATIC (robot spins itself), 2026-12-12. y agrees with CAD (crossbar 96 mm behind,
            // -3.78); x suggests the pods are swapped vs chassis_base.py (forward pod on the left, CAD's +46 mm spot).
            c.xPodOffset.set(2.128865612512131);
            c.yPodOffset.set(-3.4075767186985724);
            c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
            c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
            c.globalDistanceUnit.set(DistanceUnit.INCH);
            c.offsetUnits.set(DistanceUnit.INCH);
        });
    }

    /** Localizer first, then drivetrain, then algorithm - see Follower.java:40. */
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig()),
                new Mecanum(h, drivetrainConfig()),
                new Foresight(foresightConfig()));
    }

    private Constants() {}
}
