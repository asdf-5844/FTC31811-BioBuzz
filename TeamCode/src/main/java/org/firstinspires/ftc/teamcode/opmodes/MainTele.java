package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.commands.drive.ManualDriveCommand;
import org.firstinspires.ftc.teamcode.commands.intake.IntakeDriverCommand;
import org.firstinspires.ftc.teamcode.commands.intake.StopIntakeCommand;
import org.firstinspires.ftc.teamcode.commands.shooter.ShooterOperatorCommand;
import org.firstinspires.ftc.teamcode.commands.turret.ManualTurretCommand;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

@TeleOp(name = "Main TeleOp")
public class MainTele extends CommandOpMode {
    private Drivetrain drivetrain;
    private Intake intake;
    private Shooter shooter;
    private Turret turret;

    @Override
    public void initialize() {
        try {
            drivetrain = new Drivetrain(hardwareMap);
            intake = new Intake(hardwareMap);
            shooter = new Shooter(hardwareMap);
            turret = new Turret(hardwareMap);

            // Driver: left stick translates, right stick turns (robot-centric).
            drivetrain.setDefaultCommand(new ManualDriveCommand(drivetrain, gamepad1));

            // Operator: existing intake controls, right stick aims the turret,
            // A toggles shooter spin-up, right trigger requests one feed cycle.
            intake.setDefaultCommand(new IntakeDriverCommand(intake, gamepad2));
            turret.setDefaultCommand(new ManualTurretCommand(turret, () -> gamepad2.right_stick_x));
            shooter.setDefaultCommand(new ShooterOperatorCommand(shooter, gamepad2, this::shooterTargetVelocity));

            GamepadEx operator = new GamepadEx(gamepad2);
            operator.getGamepadButton(GamepadKeys.Button.B)
                    .whileHeld(new StopIntakeCommand(intake, gamepad2));
        } catch (RuntimeException | Error failure) {
            // CommandOpMode calls initialize() before its own cleanup block.
            try {
                stopHardware();
            } finally {
                reset();
            }
            throw failure;
        }
    }

    /**
     * Return a calibrated flywheel speed in encoder ticks/second once field position
     * and the team's shooting equation are available.
     */
    private double shooterTargetVelocity() {
        return Double.NaN;
    }

    @Override
    public void run() {
        // The scheduler runs subsystem periodic methods before command execute().
        IntakeDriverCommand.sampleActiveDriver(intake);
        super.run();

        telemetry.addData("Shooter", shooter.getState());
        telemetry.addData("Shooter Target",
                Double.isNaN(shooterTargetVelocity()) ? "Needs field-position calibration" : shooter.getTargetVelocity());
        telemetry.addData("Flywheel Velocity", shooter.getLeftVelocity());
        telemetry.addData("Turret Angle", turret.getTargetAngle());
        telemetry.addData("Intake State", intake.getState());
        telemetry.addData("Intake Request", intake.getRequest());
        telemetry.addData("Selected Side", intake.getSelectedSide());
        telemetry.addData("Configured Side", intake.getConfiguredSide());
        telemetry.addData("Front Current", intake.getFrontCurrent());
        telemetry.addData("Back Current", intake.getBackCurrent());
        telemetry.addData("Total Current", intake.getCurrent());
        telemetry.addData("Filtered Current", intake.getFilteredCurrent());
        telemetry.addData("Estimated Pollen", intake.getBallCount());
        telemetry.addData("Estimate Live", intake.isEstimateLive());
        telemetry.addData("Possession Locked", intake.isFullLatched());
        telemetry.addData("Flower Ramp", intake.getRampPosition());
        telemetry.update();
    }

    @Override
    public void end() {
        try {
            // reset() alone discards the scheduler without ending its commands.
            CommandScheduler.getInstance().cancelAll();
        } finally {
            stopHardware();
        }
    }

    private void stopHardware() {
        try {
            if (drivetrain != null) drivetrain.stop();
        } finally {
            try {
                if (shooter != null) shooter.requestStop();
            } finally {
                if (intake != null) intake.stop();
            }
        }
    }
}
