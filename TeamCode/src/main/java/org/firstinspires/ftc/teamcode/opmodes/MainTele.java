 package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import com.pedropathing.math.Pose;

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
    private Pose startingPose;
    private TravelIntakeCommand intakeControls;
    private AutoAimCommand aim;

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

    private void initializePose() {
        if (startingPose != null) {
            robot.setStartPoseOnce(startingPose);
        } else {
            robot.setStartPoseOnce(GlobalConstants.TELEOP_START);
        }
    }

    @Override
    public void initialize_loop() {
        robot.update();
        initializePose();

        if (startingPose != null) {
            telemetry.addData("Position source", "Autonomous");
        } else {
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
                    double distance = robot.getHiveDistance(alliance);
                    schedule(new ToggleFlywheelCommand(
                            robot.shooter,
                            robot.shooter.getFlywheelSpeed(distance)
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
        initializePose();
        double distance = robot.getHiveDistance(alliance);
        robot.shooter.aimForDistance(distance);
        super.run();

        // Pinpoint Stuff
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Pinpoint", robot.pinpoint.getDeviceStatus());
        telemetry.addData("Aim", aim.getStatus());
        telemetry.addData("Pose ready", robot.poseReady());
        if (robot.poseReady()) {
            Pose pose = robot.pose();
            telemetry.addData("X inches", "%.2f", pose.x());
            telemetry.addData("Y inches", "%.2f", pose.y());
            telemetry.addData("Heading", "%.2f", Math.toDegrees(pose.heading()));
            telemetry.addData("Forward velocity", "%.2f",
                    intakeControls.getForwardSpeed());
            Pose target = GlobalConstants.getHive(alliance, pose);
            telemetry.addData("Target X", target.x());
            telemetry.addData("Target Y", target.y());
            telemetry.addData("Hive distance", "%.2f",
                    robot.getHiveDistance(alliance));
            telemetry.addData("Calculated turret angle", "%.2f",
                    robot.turret.autoAim(alliance, pose));
        }
        // Shooter
        telemetry.addData("Shooter", robot.shooter.getState());

        telemetry.addData("Target ticks/s", robot.shooter.getTargetVelocity());
        telemetry.addData("Flywheel ticks/s", robot.shooter.getRightVelocity());
        telemetry.addData("Turret target", robot.turret.getTargetAngle());
        // Intake
        telemetry.addData("Holding side", robot.intake.getHoldingSide());
        telemetry.addData("Intake route", robot.intake.getConfiguredSide());
        telemetry.addData("Pivot", robot.intake.getPivot());
        telemetry.addData("Flower ramp", robot.intake.getRampPosition());
        telemetry.addData("Possession", robot.intake.getPossession());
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