package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import org.firstinspires.ftc.teamcode.commands.drive.ManualDriveCommand;
import org.firstinspires.ftc.teamcode.commands.intake.IntakeDriverCommand;
import org.firstinspires.ftc.teamcode.commands.shooter.FeedCommand;
import org.firstinspires.ftc.teamcode.commands.shooter.ShooterOperatorCommand;

import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.GlobalConstants;

@TeleOp(name = "Main TeleOp", group = "Main")
public class MainTele extends CommandOpMode {
    private Drivetrain drivetrain;
    private Intake intake;
    private Shooter shooter;
    private Turret turret;

    private FeedCommand feed;

    private GoBildaPinpointDriver pinpoint;
    private Alliance alliance = Alliance.BLUE;
    private boolean seeded;
    private String aimStatus = "Waiting";

    private int selectedVelocity = 0;

    @Override
    public void initialize() {
        // initialize hardware
        // schedule all commands
        // register unregistered subsystems
        try {
            drivetrain = new Drivetrain(hardwareMap);
            intake = new Intake(hardwareMap);
            shooter = new Shooter(hardwareMap);
            turret = new Turret(hardwareMap);

            drivetrain.setDefaultCommand(
                    new ManualDriveCommand(drivetrain, gamepad1)
            );

            intake.setDefaultCommand(
                    new IntakeDriverCommand(intake, gamepad2)
            );

            turret.setDefaultCommand(
                    new RunCommand(this::aimTurret, turret)
            );

            feed = new FeedCommand(shooter, intake);

            // PINPOINT
            pinpoint = hardwareMap.get(
                    GoBildaPinpointDriver.class, "pinpoint"
            );
            pinpoint.setOffsets(GlobalConstants.PINPOINT_X_OFFSET_MM,
                    GlobalConstants.PINPOINT_Y_OFFSET_MM,
                    DistanceUnit.MM
            );
            pinpoint.setEncoderResolution(
                    GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
            );
            pinpoint.setEncoderDirections(
                    GoBildaPinpointDriver.EncoderDirection.FORWARD,
                    GoBildaPinpointDriver.EncoderDirection.FORWARD
            );
            pinpoint.resetPosAndIMU();

        } catch (RuntimeException | Error failure) {
            try {
                stopHardware();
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

        pinpoint.update();

        if (!seeded && ready()) {
            pinpoint.setPosition(
                    new Pose2D(
                            DistanceUnit.INCH,
                            GlobalConstants.TELEOP_START_X,
                            GlobalConstants.TELEOP_START_Y,
                            AngleUnit.DEGREES,
                            GlobalConstants.TELEOP_START_HEADING
                    )
            );
            seeded = true;
        }

        telemetry.addData("Alliance (left blue, right red)", alliance);
        telemetry.addData("Pinpoint", pinpoint.getDeviceStatus());
        telemetry.addData("Ready to start", seeded && ready());
        telemetry.update();
    }

    private boolean ready() {
        return pinpoint.getDeviceStatus()
                == GoBildaPinpointDriver.DeviceStatus.READY;
    }

    @Override
    public void preRun() {
        // // runs once after "Play" is pressed, before the run() loop starts
        GamepadEx operator = new GamepadEx(gamepad2);

        operator.getGamepadButton(GamepadKeys.Button.DPAD_LEFT)
                .whenPressed(() -> changeVelocity(-100));

        operator.getGamepadButton(GamepadKeys.Button.DPAD_RIGHT)
                .whenPressed(() -> changeVelocity(100));

        operator.getGamepadButton(GamepadKeys.Button.LEFT_STICK_BUTTON)
                .whenPressed(() -> {
                    if (!gamepad2.b) {
                        schedule(new ShooterOperatorCommand(shooter, selectedVelocity));
                    }
                });

        operator.getGamepadButton(GamepadKeys.Button.RIGHT_STICK_BUTTON)
                .whenPressed(() -> {
                    if (!gamepad2.b && !gamepad2.left_stick_button
                            && shooter.getState() == Shooter.ShooterState.READY) {
                        schedule(feed);
                    }
                });
    }

    private void changeVelocity(int delta) {
        if (!gamepad2.b && shooter.getState() == Shooter.ShooterState.IDLE) {
            selectedVelocity = Math.max(0, Math.min(2000, selectedVelocity + delta));
        }
    }

    private void aimTurret() {
        if (!seeded || !ready()) {
            aimStatus = "Holding - check Pinpoint";
            return;
        }

        Pose2D pose = pinpoint.getPosition();

        double x = pose.getX(DistanceUnit.INCH);
        double y = pose.getY(DistanceUnit.INCH);
        double heading = pose.getHeading(AngleUnit.DEGREES);

        telemetry.addData("X inches", x);
        telemetry.addData("Y inches", y);
        telemetry.addData("Heading degrees", heading);

        double angle = turret.autoAim(alliance, x, y, heading);

        if (!Double.isFinite(x) || !Double.isFinite(y)
                || !Double.isFinite(angle) || angle < Turret.MIN_ANGLE
                || angle > Turret.MAX_ANGLE
                || Math.abs(angle - turret.getTargetAngle()) > 180) {

            aimStatus = "Holding - check pose or turn chassis";
            return;
        }

        turret.setTargetAngle(angle);
        aimStatus = "Tracking";
    }

    @Override
    public void run() {
        pinpoint.update();
        if (gamepad2.b) {
            feed.cancel();
            shooter.requestStop();
        }

        super.run();

        // PINPOINT
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Pinpoint", pinpoint.getDeviceStatus());
        telemetry.addData("Aim", aimStatus);
        // SHOOTER
        telemetry.addData("Shooter", shooter.getState());
        telemetry.addData("Selected ticks/s", selectedVelocity);
        telemetry.addData("Target ticks/s", shooter.getTargetVelocity());
        telemetry.addData("Flywheel ticks/s", shooter.getRightVelocity());
        // TURRET
        telemetry.addData("Turret target", turret.getTargetAngle());
        // INTAKE
        if (intake.getConfiguredSide() == null) {
            telemetry.addData("Intake route", "Switching");
        } else {
            telemetry.addData("Intake route", intake.getConfiguredSide());
        }
        telemetry.addData("Pivot", intake.getPivot());
        telemetry.addData("Flower ramp", intake.getRampPosition());
        telemetry.addData("Estimated pollen", intake.getBallCount());
        telemetry.addData("Live estimate", intake.isEstimateLive());
        telemetry.addData("Filtered amps", intake.getFilteredCurrent());

        telemetry.update();
    }

    @Override
    public void end() {
        try {
            CommandScheduler.getInstance().cancelAll();
        } finally {
            stopHardware();
        }
    }

    private void stopHardware() {
        try {
            if (drivetrain != null) {
                drivetrain.stop();
            }
        } finally {
            try {
                if (shooter != null) {
                    shooter.requestStop();
                }
            } finally {
                if (intake != null) {
                    intake.stop();
                }
            }
        }
    }
}