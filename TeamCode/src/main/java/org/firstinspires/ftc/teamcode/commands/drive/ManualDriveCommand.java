package org.firstinspires.ftc.teamcode.commands.drive;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;

// Robot-centric mecanum driving
public class ManualDriveCommand extends CommandBase {
    private static final double STICK_DEADZONE = 0.05;
    private final Drivetrain drivetrain;
    private final Gamepad gamepad;

    public ManualDriveCommand(Drivetrain drivetrain, Gamepad gamepad) {
        this.drivetrain = drivetrain;
        this.gamepad = gamepad;
        addRequirements(drivetrain);
    }

    @Override
    public void execute() {
        drivetrain.drive(
                deadzone(-gamepad.left_stick_y),
                deadzone(gamepad.left_stick_x),
                deadzone(gamepad.right_stick_x));
    }

    @Override
    public void end(boolean interrupted) {
        drivetrain.stop();
    }

    private static double deadzone(double value) {
        return Math.abs(value) <= STICK_DEADZONE ? 0.0 : value;
    }
}
