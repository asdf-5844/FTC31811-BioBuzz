package org.firstinspires.ftc.teamcode.commands.shooter;

import com.seattlesolvers.solverslib.command.InstantCommand;

import org.firstinspires.ftc.teamcode.subsystems.Shooter;

public class ShooterOperatorCommand extends InstantCommand {
    // InstantCommand executes an action once and immediately finishes.
    public ShooterOperatorCommand(Shooter shooter, double target) {

        super(() -> {
            if (shooter.getState() == Shooter.ShooterState.IDLE) {
                shooter.requestSpinUp(target);
            } else {
                shooter.requestStop();
            }
        }, shooter);
    }
}