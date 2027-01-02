package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.subsystems.FieldCentricDT;

@TeleOp(name = "Field Centric Test", group = "Tests")
public class FieldCentricTest extends CommandOpMode {
    private FieldCentricDT drivetrain;
    private boolean fieldCentric = true;
    private static final double STICK_DEADZONE = 0.05;

    @Override
    public void initialize() {
        drivetrain = new FieldCentricDT(hardwareMap);
        drivetrain.setDriveSpeedMultiplier(0.8);
    }

    @Override
    public void initialize_loop() {
        drivetrain.update();

        telemetry.addData("Pinpoint", drivetrain.getStatus());
        telemetry.addData("Ready", drivetrain.isReady());
        telemetry.addData("Heading", Math.toDegrees(drivetrain.getHeading()));

        telemetry.update();
    }

    @Override
    public void preRun() {
        GamepadEx driver = new GamepadEx(gamepad1);

        driver.getGamepadButton(GamepadKeys.Button.A)
                .whenPressed(() -> {
                    if (drivetrain.isReady()) {
                        drivetrain.resetYaw();
                    }
                });

        driver.getGamepadButton(GamepadKeys.Button.X)
                .whenPressed(() -> fieldCentric = !fieldCentric);
    }

    @Override
    public void run() {
        drivetrain.update();
        super.run();

        double forward = deadzone(-gamepad1.left_stick_y);
        double right = deadzone(gamepad1.left_stick_x);
        double rotate = deadzone(gamepad1.right_stick_x);

        double speed = 1.0;

        drivetrain.setDriveSpeedMultiplier(speed);

        if (fieldCentric) {
            if (drivetrain.isReady()
                    && Double.isFinite(drivetrain.getHeading())) {
                drivetrain.driveFieldRelative(forward, right, rotate);
            } else {
                drivetrain.stop();
            }
        } else {
            drivetrain.driveRobotRelative(forward, right, rotate);
        }

        telemetry.addData("Drive mode",
                fieldCentric ? "FIELD CENTRIC" : "ROBOT CENTRIC");

        telemetry.addData("Pinpoint", drivetrain.getStatus());
        telemetry.addData("Heading", "%.2f", Math.toDegrees(drivetrain.getHeading()));
        telemetry.addData("Speed multiplier", speed);

        telemetry.addData("Forward", "%.2f", forward);
        telemetry.addData("Strafe", "%.2f", right);
        telemetry.addData("Rotation", "%.2f", rotate);

        telemetry.update();
    }

    private double deadzone(double value) {
        return Math.abs(value) <= STICK_DEADZONE ? 0.0 : value;
    }

    @Override
    public void end() {
        if (drivetrain != null) {
            drivetrain.stop();
        }
    }
}