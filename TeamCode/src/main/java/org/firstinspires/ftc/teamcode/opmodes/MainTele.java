package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.commands.drive.ManualDriveCommand;
import org.firstinspires.ftc.teamcode.commands.intake.IntakeDriverCommand;
import org.firstinspires.ftc.teamcode.commands.shooter.FeedCommand;
import org.firstinspires.ftc.teamcode.commands.shooter.ShooterOperatorCommand;

import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.GlobalConstants;

@TeleOp(name = "Main TeleOp", group = "Main")
public class MainTele extends CommandOpMode {

    private Robot robot;
    private FeedCommand feed;

    private Alliance alliance = Alliance.BLUE;

    private int selectedVelocity = 0;
    private String aimStatus = "Waiting";

    @Override
    public void initialize() {
        try {
            robot = new Robot(hardwareMap);
            robot.configurePinpoint();

            robot.drivetrain.setDefaultCommand(
                    new ManualDriveCommand(robot.drivetrain, gamepad1)
            );

            robot.intake.setDefaultCommand(
                    new IntakeDriverCommand(robot.intake, gamepad2)
            );

            robot.turret.setDefaultCommand(
                    new RunCommand(this::aimTurret, robot.turret)
            );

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
        GamepadEx operator = new GamepadEx(gamepad2);

        operator.getGamepadButton(GamepadKeys.Button.DPAD_LEFT)
                .whenPressed(() -> changeVelocity(-100));

        operator.getGamepadButton(GamepadKeys.Button.DPAD_RIGHT)
                .whenPressed(() -> changeVelocity(100));

        operator.getGamepadButton(GamepadKeys.Button.LEFT_STICK_BUTTON)
                .whenPressed(() -> {
                    if (!gamepad2.b) {
                        schedule(
                                new ShooterOperatorCommand(
                                        robot.shooter, selectedVelocity
                                )
                        );
                    }
                });

        operator.getGamepadButton(GamepadKeys.Button.RIGHT_STICK_BUTTON)
                .whenPressed(() -> {
                    if (!gamepad2.b
                            && !gamepad2.left_stick_button
                            && robot.shooter.getState() == Shooter.ShooterState.READY) {

                        schedule(feed);
                    }
                });
    }

    private void changeVelocity(int delta) {

        if (!gamepad2.b && robot.shooter.getState() == Shooter.ShooterState.IDLE) {
            selectedVelocity = Math.max(0, Math.min(2000, selectedVelocity + delta));
        }
    }

    private void aimTurret() {
        if (!robot.poseReady()) {
            aimStatus = "Holding - check Pinpoint";
            return;
        }

        Pose2D pose = robot.pinpoint.getPosition();

        double x = pose.getX(DistanceUnit.INCH);
        double y = pose.getY(DistanceUnit.INCH);
        double heading = pose.getHeading(AngleUnit.DEGREES);

        telemetry.addData("X inches", x);
        telemetry.addData("Y inches", y);
        telemetry.addData("Heading degrees", heading);

        double angle = robot.turret.autoAim(alliance, x, y, heading);

        if (!Double.isFinite(x)
                || !Double.isFinite(y)
                || !Double.isFinite(angle)
                || angle < Turret.MIN_ANGLE
                || angle > Turret.MAX_ANGLE
                || Math.abs(angle - robot.turret.getTargetAngle()) > 180) {

            aimStatus = "Holding - check pose or turn chassis";
            return;
        }

        robot.turret.setTargetAngle(angle);
        aimStatus = "Tracking";
    }

    @Override
    public void run() {
        robot.update();

        if (gamepad2.b) {
            feed.cancel();
            robot.shooter.requestStop();
        }

        super.run();

        telemetry.addData("Alliance", alliance);
        telemetry.addData("Pinpoint", robot.pinpoint.getDeviceStatus());
        telemetry.addData("Aim", aimStatus);

        telemetry.addData("Shooter", robot.shooter.getState());
        telemetry.addData("Selected ticks/s", selectedVelocity);
        telemetry.addData("Target ticks/s", robot.shooter.getTargetVelocity());
        telemetry.addData("Flywheel ticks/s", robot.shooter.getRightVelocity());

        telemetry.addData("Turret target", robot.turret.getTargetAngle());

        if (robot.intake.getConfiguredSide() == null) {
            telemetry.addData("Intake route", "Switching");
        } else {
            telemetry.addData("Intake route", robot.intake.getConfiguredSide());
        }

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