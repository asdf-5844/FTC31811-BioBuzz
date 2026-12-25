package org.firstinspires.ftc.teamcode.commands.intake;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.subsystems.Intake;

// Stops the intake stopped while B is pressed, without disabling the ramp or reset controls.
public class StopIntakeCommand extends IntakeDriverCommand {
    public StopIntakeCommand(Intake intake, Gamepad gamepad) {
        super(intake, gamepad);
    }

    @Override
    public void initialize() {
        intake.stop();
    }
}
