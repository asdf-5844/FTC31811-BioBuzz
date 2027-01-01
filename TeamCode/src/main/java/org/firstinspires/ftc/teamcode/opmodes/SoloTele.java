package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.commands.drive.ManualDriveCommand;
import org.firstinspires.ftc.teamcode.commands.intake.IntakeDriverCommand;
import org.firstinspires.ftc.teamcode.commands.shooter.FeedCommand;
import org.firstinspires.ftc.teamcode.commands.shooter.ToggleFlywheelCommand;
import org.firstinspires.ftc.teamcode.commands.turret.AutoAimCommand;

import org.firstinspires.ftc.teamcode.subsystems.Shooter;

import org.firstinspires.ftc.teamcode.Alliance;
import org.firstinspires.ftc.teamcode.GlobalConstants;

@TeleOp(name = "[OLD] Solo TeleOp", group = "Main")
public class SoloTele extends CommandOpMode {

    private Robot robot;
    private FeedCommand feed;

    private Alliance alliance = Alliance.BLUE;

    private double hiveDistance = Double.NaN;
    private AutoAimCommand aim;

    @Override
    public void initialize() {
        try {
            robot = new Robot(hardwareMap);
            robot.configurePinpoint();

            robot.drivetrain.setDefaultCommand(
                    new ManualDriveCommand(robot.drivetrain, gamepad1)
            );

            robot.intake.setDefaultCommand(
                    new IntakeDriverCommand(robot.intake, gamepad1) // now gamepad 1
            );

            aim = new AutoAimCommand(robot, () -> alliance);
            robot.turret.setDefaultCommand(aim);

            feed = new FeedCommand(robot.shooter, robot.intake);

        } catch (RuntimeException | Error failure) {
            try {
                if (robot != null) {
                    robot.stop();
                }
            } finally {
                reset();
            }
            throw failure;
        }
    }

    @Override
    public void initialize_loop() {
        if (gamepad2.dpad_left) {
            alliance = Alliance.BLUE;
        } else if (gamepad2.dpad_right) {
            alliance = Alliance.RED;
        }

        robot.update();

        robot.setStartPoseOnce(GlobalConstants.TELEOP_START_X,
                GlobalConstants.TELEOP_START_Y,
                GlobalConstants.TELEOP_START_HEADING
        );

        telemetry.addData("Alliance", alliance);
        telemetry.addData("Pinpoint", robot.pinpoint.getDeviceStatus());
        telemetry.addData("Ready to start", robot.poseReady());

        telemetry.update();
    }

    @Override
    public void preRun() {
        GamepadEx operator = new GamepadEx(gamepad1);

        operator.getGamepadButton(GamepadKeys.Button.DPAD_LEFT)
                .whenPressed(() -> {
                    if (!gamepad1.b) {
                        schedule(new ToggleFlywheelCommand(
                                robot.shooter,
                                robot.shooter.getFlywheelSpeed(hiveDistance)
                        ));
                    }
                });

        operator.getGamepadButton(GamepadKeys.Button.DPAD_RIGHT)
                .whenPressed(() -> {
                    if (!gamepad1.b && !gamepad1.dpad_left
                            && robot.shooter.getState() == Shooter.ShooterState.READY) {
                        schedule(feed);
                    }
                });
    }

    @Override
    public void run() {
        robot.update();
        hiveDistance = robot.getHiveDistance(alliance);
        robot.shooter.aimForDistance(hiveDistance);

        if (gamepad1.b) {
            feed.cancel();
            robot.shooter.requestStop();
        }

        super.run();

        telemetry.addData("Alliance", alliance);
        telemetry.addData("Pinpoint", robot.pinpoint.getDeviceStatus());
        telemetry.addData("Aim", aim.getStatus());
        if (robot.poseReady()) {
            Pose2D pose = robot.pinpoint.getPosition();
            telemetry.addData("X inches", pose.getX(DistanceUnit.INCH));
            telemetry.addData("Y inches", pose.getY(DistanceUnit.INCH));
            telemetry.addData("Heading degrees", pose.getHeading(AngleUnit.DEGREES));
        }

        telemetry.addData("Shooter", robot.shooter.getState());
        telemetry.addData("Target ticks/s", robot.shooter.getTargetVelocity());
        telemetry.addData("Flywheel ticks/s", robot.shooter.getRightVelocity());
        telemetry.addData("Hive distance", hiveDistance);
        telemetry.addData(
                "Calculated ticks/s",
                robot.shooter.getFlywheelSpeed(hiveDistance)
        );

        telemetry.addData("Turret target", robot.turret.getTargetAngle());

        telemetry.addData("Intake route", robot.intake.getConfiguredSide());
        telemetry.addData("Pivot", robot.intake.getPivot());
        telemetry.addData("Flower ramp", robot.intake.getRampPosition());
        telemetry.addData("Estimated pollen", robot.intake.getBallCount());
        telemetry.addData("Live estimate", robot.intake.isEstimateLive());
        telemetry.addData("Filtered amps", robot.intake.getFilteredCurrent());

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