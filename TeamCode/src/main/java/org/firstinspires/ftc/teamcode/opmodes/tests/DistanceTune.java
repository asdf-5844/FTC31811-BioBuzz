package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys.Button;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import org.firstinspires.ftc.teamcode.GlobalConstants;
import org.firstinspires.ftc.teamcode.Robot;

import org.firstinspires.ftc.teamcode.commands.drive.ManualDriveCommand;
import org.firstinspires.ftc.teamcode.commands.intake.IntakeDriverCommand;
import org.firstinspires.ftc.teamcode.commands.shooter.FeedCommand;
import org.firstinspires.ftc.teamcode.commands.shooter.ToggleFlywheelCommand;
import org.firstinspires.ftc.teamcode.commands.turret.AutoAimCommand;

import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.util.Alliance;

@TeleOp(name = "Velocity Distance Tune", group = "Test")
public class DistanceTune extends CommandOpMode {
    private Robot robot;
    private FeedCommand feed;
    private AutoAimCommand aim;
    private Alliance alliance = Alliance.BLUE;
    private int speed = 1500;

    @Override
    public void initialize() {
        robot = new Robot(hardwareMap);
        robot.configurePinpoint();

        robot.drivetrain.setDefaultCommand(
                new ManualDriveCommand(robot.drivetrain, gamepad1)
        );

        robot.intake.setDefaultCommand(
                new IntakeDriverCommand(robot.intake, gamepad2)
        );

        aim = new AutoAimCommand(robot, () -> alliance);

        robot.turret.setDefaultCommand(aim);

        feed = new FeedCommand(robot.shooter, robot.intake);
    }

    @Override
    public void initialize_loop() {
        if (gamepad2.dpad_left) {
            alliance = Alliance.BLUE;
        } else if (gamepad2.dpad_right) {
            alliance = Alliance.RED;
        }

        robot.update();

        robot.setStartPoseOnce(
                GlobalConstants.TELEOP_START_X,
                GlobalConstants.TELEOP_START_Y,
                GlobalConstants.TELEOP_START_HEADING
        );

        telemetry.addData("Alliance", alliance);
        telemetry.addData("Ready", robot.poseReady());

        telemetry.update();
    }

    @Override
    public void preRun() {
        GamepadEx driver = new GamepadEx(gamepad1);
        GamepadEx operator = new GamepadEx(gamepad2);

        driver.getGamepadButton(Button.DPAD_UP)
                .whenPressed(() -> adjustSpeed(25));

        driver.getGamepadButton(Button.DPAD_DOWN)
                .whenPressed(() -> adjustSpeed(-25));

        operator.getGamepadButton(Button.DPAD_LEFT)
                .whenPressed(() -> {
                    if (!gamepad2.b) {
                        schedule(new ToggleFlywheelCommand(
                                robot.shooter, speed
                        ));
                    }
                });

        operator.getGamepadButton(Button.DPAD_RIGHT)
                .whenPressed(() -> {
                    if (!gamepad2.b && !gamepad2.dpad_left
                            && robot.shooter.getState() == Shooter.ShooterState.READY) {

                        schedule(feed);
                    }
                });
    }

    private void adjustSpeed(int change) {
        if (robot.shooter.getState() == Shooter.ShooterState.FEEDING) {
            return;
        }

        speed = Math.max(1200, Math.min(2000, speed + change));

        if (robot.shooter.getState() != Shooter.ShooterState.IDLE) {
            robot.shooter.requestSpinUp(speed);
        }
    }

    private double getDistance() {
        Pose2D pose = robot.pinpoint.getPosition();

        double x = pose.getX(DistanceUnit.INCH);
        double y = pose.getY(DistanceUnit.INCH);

        boolean scoring = y > GlobalConstants.CENTER_LINE;

        double goalX;
        double goalY;

        if (alliance == Alliance.BLUE) {
            goalX = scoring ? GlobalConstants.blueScoringX : GlobalConstants.blueAudienceX;
            goalY = scoring ? GlobalConstants.blueScoringY : GlobalConstants.blueAudienceY;
        } else {
            goalX = scoring ? GlobalConstants.redScoringX : GlobalConstants.redAudienceX;
            goalY = scoring ? GlobalConstants.redScoringY : GlobalConstants.redAudienceY;
        }

        return Math.hypot(goalX - x, goalY - y);
    }

    @Override
    public void run() {
        robot.update();

        if (gamepad2.b) {
            feed.cancel();
            robot.shooter.requestStop();
        }

        super.run();

        if (robot.poseReady()) {

            double distance = getDistance();

            telemetry.addData("Distance (in)", distance);
            telemetry.addData("Equation (ticks/s)",
                    robot.shooter.getFlywheelSpeed(distance));

        } else {
            telemetry.addData("Distance", "Pinpoint unavailable");
        }

        telemetry.addData("Selected (ticks/s)", speed);
        telemetry.addData("Measured (ticks/s)",
                robot.shooter.getRightVelocity());

        telemetry.addData("Shooter", robot.shooter.getState());
        telemetry.addData("Aim", aim.getStatus());

        telemetry.update();
    }

    @Override
    public void end() {
        try {
            CommandScheduler.getInstance().cancelAll();
        } finally {
            robot.stop();
        }
    }
}