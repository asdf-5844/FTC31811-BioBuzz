package org.firstinspires.ftc.teamcode.commands.intake;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.Intake;

public class IntakeDriverCommand extends CommandBase {
    protected final Intake intake;
    private final Gamepad gamepad;

    public IntakeDriverCommand(Intake intake, Gamepad gamepad) {
        this.intake = intake;
        this.gamepad = gamepad;
        addRequirements(intake);
    }

    @Override
    public void initialize() {
        intake.syncButtons(gamepad);
    }

    @Override
    public void execute() {
        intake.handleGamepad(gamepad);
    }

    @Override
    public void end(boolean interrupted) {
        intake.stop();
    }
}