package org.firstinspires.ftc.teamcode.pedro;

import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import com.pedropathing.algorithm.ForesightConfig;

import org.junit.Test;

/**
 * Covers the half of {@link Constants} that does not touch hardware.
 * <p>
 * {@code drivetrainConfig()} and {@code localizerConfig()} cannot be tested
 * here - they construct Android/FTC SDK types that do not exist on a plain JVM.
 * MecanumTuner and PinpointTuner are what check those.
 * <p>
 * Run: ./gradlew :TeamCode:testDebugUnitTest
 */
public class ConstantsTest {

    /**
     * Every ConfigVar.required() in ForesightConfig throws if it is read while
     * unset, and the positive()/nonnull() validators throw on a bad value - so
     * building the config proves a pasted tuner block filled in all required
     * fields with legal values. Unset, that surfaces as a crash in
     * RobotOpMode.initSubsystems() on the robot.
     */
    @Test
    public void foresightConfigSatisfiesEveryRequiredFieldAndValidator() {
        ForesightConfig config = Constants.foresightConfig();

        assertNotNull(config.forwardTranslational.get());
        assertNotNull(config.strafeTranslational.get());
        assertNotNull(config.headingFeedback.get());
        assertNotNull(config.coast.get());
        assertNotNull(config.brake.get());
        assertNotNull(config.linearBrakeCoefficients.get());
        assertNotNull(config.quadraticBrakeCoefficients.get());
        assertNotNull(config.headingBrakeCoefficients.get());
    }

    /**
     * A mecanum chassis strafes slower than it drives forward. If a re-tune
     * ever inverts that, the axes were swapped when pasting (or the wheels
     * are in the wrong corners again).
     */
    @Test
    public void strafeIsSlowerThanForward() {
        ForesightConfig config = Constants.foresightConfig();
        assertTrue(config.maxAchievableStrafeVelocity.get() < config.maxAchievableForwardVelocity.get());
    }
}
