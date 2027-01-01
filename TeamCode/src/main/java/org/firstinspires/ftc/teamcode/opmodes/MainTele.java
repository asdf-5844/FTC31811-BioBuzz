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
import org.firstinspires.ftc.teamcode.commands.intake.TravelIntakeCommand;
import org.firstinspires.ftc.teamcode.commands.shooter.FeedCommand;
import org.firstinspires.ftc.teamcode.commands.shooter.ToggleFlywheelCommand;
import org.firstinspires.ftc.teamcode.commands.turret.AutoAimCommand;

import org.firstinspires.ftc.teamcode.subsystems.Shooter;

import org.firstinspires.ftc.teamcode.Alliance;
import org.firstinspires.ftc.teamcode.GlobalConstants;
import org.firstinspires.ftc.teamcode.GlobalDataStorage;

@TeleOp(name = "Main TeleOp", group = "Main")
public class MainTele extends CommandOpMode {

    private Robot robot;
    private FeedCommand feed;

    private Alliance alliance;
    private Pose2D startingPose;
    private TravelIntakeCommand intakeControls;
    private AutoAimCommand aim;
    private static final double SHOOTER_VELOCITY = 1500;

    @Override
    public void initialize() {
        try {
            robot = new Robot(hardwareMap);
            alliance = GlobalDataStorage.alliance;
            startingPose = GlobalDataStorage.robotPose;
            GlobalDataStorage.reset();

            robot.configurePinpoint();

            robot.drivetrain.setDefaultCommand(
                    new ManualDriveCommand(robot.drivetrain, gamepad1)
            );

            intakeControls = new TravelIntakeCommand(
                    robot, gamepad1, gamepad2
            );
            robot.intake.setDefaultCommand(intakeControls);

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
        robot.update();

        if (startingPose != null) {
            robot.setStartPoseOnce(
                    startingPose.getX(DistanceUnit.INCH),
                    startingPose.getY(DistanceUnit.INCH),
                    startingPose.getHeading(AngleUnit.DEGREES)
            );
            telemetry.addData("Position source", "Autonomous");
        } else {
            robot.setStartPoseOnce(
                    GlobalConstants.TELEOP_START_X,
                    GlobalConstants.TELEOP_START_Y,
                    GlobalConstants.TELEOP_START_HEADING
            );
            telemetry.addData("Position source", "GlobalConstants");
        }
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Pinpoint", robot.pinpoint.getDeviceStatus());
        telemetry.addData("Ready to start", robot.poseReady());
        telemetry.update();
    }

    @Override
    public void preRun() {
        GamepadEx driver = new GamepadEx(gamepad1);

        driver.getGamepadButton(GamepadKeys.Button.A)
                .whenPressed(() -> {
                    schedule(new ToggleFlywheelCommand(
                            robot.shooter, SHOOTER_VELOCITY
                    ));
                });

        driver.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER)
                .whenPressed(() -> {
                    if (!gamepad1.a
                            && robot.shooter.getState() == Shooter.ShooterState.READY) {
                        schedule(feed);
                    }
                });
    }

    @Override
    public void run() {
        robot.update();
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