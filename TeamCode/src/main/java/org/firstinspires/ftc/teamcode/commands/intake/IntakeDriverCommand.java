package org.firstinspires.ftc.teamcode.commands.intake;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.command.CommandScheduler;

import org.firstinspires.ftc.teamcode.subsystems.Intake;

// Continuously applies the driver intake and ramp controls.
public class IntakeDriverCommand extends CommandBase {
    protected final Intake intake;
    private final Gamepad gamepad;

    public IntakeDriverCommand(Intake intake, Gamepad gamepad) {
        this.intake = intake;
        this.gamepad = gamepad;
        addRequirements(intake);
    }

    /**
     * Sample before subsystem periodic runs, but only when a driver command owns the intake.
     * This prevents a pending route from starting with a stale button state.
     */
    public static void sampleActiveDriver(Intake intake) {
        Command owner = CommandScheduler.getInstance().requiring(intake);
        if (owner instanceof IntakeDriverCommand) {
            ((IntakeDriverCommand) owner).sampleControls();
        }
    }

    private void sampleControls() {
        intake.handleGamepad(gamepad);
    }

    @Override
    public void execute() {
        // The subsystem resolves simultaneous buttons in one place, so stop and reverse
        // keep their original priority. It also handles ramp motion and the Y edge.
        sampleControls();
    }

    @Override
    public void end(boolean interrupted) {
        intake.stop();
    }
}
