package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.CommandScheduler;

import org.firstinspires.ftc.teamcode.commands.drive.ManualDriveCommand;
import org.firstinspires.ftc.teamcode.commands.intake.IntakeDriverCommand;
import org.firstinspires.ftc.teamcode.commands.shooter.FeedCommand;
import org.firstinspires.ftc.teamcode.commands.shooter.ShooterOperatorCommand;
import org.firstinspires.ftc.teamcode.commands.turret.ManualTurretCommand;

import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

@TeleOp(name = "Main TeleOp", group = "Main")
public class MainTele extends CommandOpMode {
    private Drivetrain drivetrain;
    private Intake intake;
    private Shooter shooter;
    private Turret turret;

    private FeedCommand feed;
    private boolean lastLeftStickButton;
    private boolean lastRightStickButton;
    private boolean lastLeft;
    private boolean lastRight;
    private int selectedVelocity = 0;

    @Override
    public void initialize() {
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
                    new ManualTurretCommand(turret, () -> gamepad2.right_stick_x)
            );
            feed = new FeedCommand(shooter, intake);
            CommandScheduler.getInstance().addButton(
                    this::readOperator
            );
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
    public void preRun() {
        rememberButtons();
    }

    private void rememberButtons() {
        lastLeftStickButton = gamepad2.left_stick_button;
        lastRightStickButton = gamepad2.right_stick_button;
        lastLeft = gamepad2.dpad_left;
        lastRight = gamepad2.dpad_right;
    }

    private void readOperator() {
        if (gamepad2.b) {
            feed.cancel();
            shooter.requestStop();
        } else if (gamepad2.left_stick_button && !lastLeftStickButton) {

            schedule(new ShooterOperatorCommand(shooter, selectedVelocity));
        } else if (shooter.getState() == Shooter.ShooterState.IDLE) {

            if (gamepad2.dpad_right && !lastRight) {
                selectedVelocity = Math.min(2000, selectedVelocity + 100);
            }
            if (gamepad2.dpad_left && !lastLeft) {
                selectedVelocity = Math.max(0, selectedVelocity - 100);
            }
        } else if (gamepad2.right_stick_button && !lastRightStickButton
                && shooter.getState() == Shooter.ShooterState.READY) {

            schedule(feed);
        }
        rememberButtons();
    }

    @Override
    public void run() {
        super.run();
        // SHOOTER
        telemetry.addData("Shooter", shooter.getState());
        telemetry.addData("Selected ticks/s", selectedVelocity);
        telemetry.addData("Target ticks/s", shooter.getTargetVelocity());
        telemetry.addData("Left ticks/s", shooter.getLeftVelocity());
        telemetry.addData("Right ticks/s", shooter.getRightVelocity());
        // TURRET
        telemetry.addData("Turret target", turret.getTargetAngle());
        // INTAKE/TRANSFER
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