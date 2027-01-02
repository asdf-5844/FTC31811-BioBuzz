package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys.Button;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.GlobalConstants;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.Alliance;

import org.firstinspires.ftc.teamcode.commands.drive.ManualDriveCommand;
import org.firstinspires.ftc.teamcode.commands.turret.AutoAimCommand;

import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

@TeleOp(name = "Velocity Distance Tuner", group = "Tests")
public class DistanceTune extends CommandOpMode {
    private Robot robot;
    private AutoAimCommand aim;
    private Alliance alliance = Alliance.BLUE;
    private int speed = 1500;
    private static final int MIN_SPEED = 1200;
    private static final int MAX_SPEED = 2000;

    @Override
    public void initialize() {
        robot = new Robot(hardwareMap);
        robot.configurePinpoint();

        robot.drivetrain.setDefaultCommand(
                new ManualDriveCommand(robot.drivetrain, gamepad1)
        );

        aim = new AutoAimCommand(robot, () -> alliance);

        robot.turret.setDefaultCommand(aim);
    }

    @Override
    public void initialize_loop() {
        if (gamepad1.dpad_left) {
            alliance = Alliance.BLUE;
        } else if (gamepad1.dpad_right) {
            alliance = Alliance.RED;
        }

        robot.update();
        robot.setStartPoseOnce(GlobalConstants.TELEOP_START);

        telemetry.addData("Alliance", alliance);
        telemetry.addData("Pinpoint", robot.pinpoint.getDeviceStatus());
        telemetry.addData("Ready", robot.poseReady());

        telemetry.update();
    }

    @Override
    public void preRun() {
        GamepadEx driver = new GamepadEx(gamepad1);

        driver.getGamepadButton(Button.DPAD_UP)
                .whenPressed(() -> adjustSpeed(25));

        driver.getGamepadButton(Button.DPAD_DOWN)
                .whenPressed(() -> adjustSpeed(-25));

        driver.getGamepadButton(Button.DPAD_RIGHT)
                .whenPressed(() -> adjustSpeed(100));

        driver.getGamepadButton(Button.DPAD_LEFT)
                .whenPressed(() -> adjustSpeed(-100));

        driver.getGamepadButton(Button.A)
                .whenPressed(() -> {
                    if (gamepad1.left_bumper) {
                        return;
                    }

                    if (robot.shooter.getState()
                            == Shooter.ShooterState.IDLE) {
                        robot.shooter.requestTuningSpeed(speed);
                    } else {
                        robot.shooter.requestStop();
                    }
                });

        driver.getGamepadButton(Button.X)
                .whenPressed(() -> robot.intake.cycleRails());

        driver.getGamepadButton(Button.B)
                .whenPressed(() -> robot.intake.cyclePivot());
    }

    private void adjustSpeed(int change) {
        speed = Math.max(MIN_SPEED, Math.min(MAX_SPEED, speed + change));

        if (robot.shooter.getState() != Shooter.ShooterState.IDLE
                && !gamepad1.left_bumper) {
            robot.shooter.requestTuningSpeed(speed);
        }
    }

    @Override
    public void run() {
        robot.update();
        robot.setStartPoseOnce(GlobalConstants.TELEOP_START);

        super.run();

        if (gamepad1.left_bumper) {
            robot.shooter.requestStop();
            robot.intake.stop();

        } else if (gamepad1.right_trigger > 0.5) {
            robot.intake.setMotors(
                    -Intake.REVERSE_POWER,
                    -Intake.REVERSE_POWER
            );

        } else if (gamepad1.left_trigger > 0.5) {
            robot.intake.intakeBoth();

        } else {
            robot.intake.stop();
        }

        telemetry.addLine("----- DISTANCE TUNING -----");

        telemetry.addData("Alliance", alliance);

        if (robot.poseReady()) {
            Pose pose = robot.pose();

            double distance = robot.getHiveDistance(alliance);

            telemetry.addData("Distance (in)", "%.2f", distance);

            telemetry.addData("Equation (ticks/s)", "%.1f",
                    robot.shooter.getFlywheelSpeed(distance));

            telemetry.addData("X", "%.2f", pose.x());
            telemetry.addData("Y", "%.2f", pose.y());

            telemetry.addData("Heading", "%.2f",
                    Math.toDegrees(pose.heading()));
        } else {
            telemetry.addData("Distance", "Pinpoint unavailable");
        }

        telemetry.addLine("----- FLYWHEEL -----");

        telemetry.addData("Selected velocity", speed);

        telemetry.addData("Target velocity",
                robot.shooter.getTargetVelocity());

        telemetry.addData("Measured velocity", "%.1f",
                robot.shooter.getRightVelocity());

        telemetry.addData("Shooter state", robot.shooter.getState());

        telemetry.addLine("----- TURRET -----");

        telemetry.addData("Aim", aim.getStatus());

        telemetry.addData("Turret angle", "%.2f",
                robot.turret.getTargetAngle());

        telemetry.update();
    }

    @Override
    public void end() {
        try {
            CommandScheduler.getInstance().cancelAll();
        } finally {
            if (robot != null) {
                robot.stop();
            }
        }
    }
}