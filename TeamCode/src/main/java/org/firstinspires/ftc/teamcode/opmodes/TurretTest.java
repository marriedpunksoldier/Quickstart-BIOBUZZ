package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.DriveUtils;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

/**
 * Turret servo movement check through {@link TurretSubsystem}, the code TeleOp uses. No Limelight, drive or
 * intake. Not a competition OpMode.
 * <p>
 * START centers the turret. gamepad1: A = center, X = left limit, B = right limit (the code's
 * TURRET_MIN / TURRET_MAX, measured with Turret Bench), right stick X = turn by hand at TeleOp's speed.
 */
@Disabled
@TeleOp(name = "Turret Test", group = "Test")
public class TurretTest extends OpMode {

    /** Same as TeleopBase's MANUAL_TURRET_STEP. */
    static final double MANUAL_STEP = 0.01;

    private TurretSubsystem turret;

    @Override
    public void init() {
        turret = new TurretSubsystem(hardwareMap);
        telemetry.addLine("A center, X left limit, B right limit, right stick by hand");
    }

    @Override
    public void start() {
        turret.center();
    }

    @Override
    public void loop() {
        double manual = DriveUtils.applyDeadzone(gamepad1.right_stick_x);
        if (gamepad1.a) turret.center();
        else if (gamepad1.x) turret.setPosition(TurretSubsystem.TURRET_MAX);
        else if (gamepad1.b) turret.setPosition(TurretSubsystem.TURRET_MIN);
        else if (manual != 0) turret.setPosition(turret.getPosition() - manual * MANUAL_STEP);

        telemetry.addData("Turret", "%.2f  (%.1f deg from center)", turret.getPosition(), turret.getAngleDeg());
        telemetry.update();
    }
}
