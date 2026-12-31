package org.firstinspires.ftc.teamcode.commands.intake;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.Intake;

public class IntakeDriverCommand extends CommandBase {
    private final Intake intake;
    private final Gamepad gamepad;
    private boolean previousA, previousX, previousY;
    public IntakeDriverCommand(Intake intake, Gamepad gamepad) {
        this.intake = intake;
        this.gamepad = gamepad;
        addRequirements(intake);
    }

    private void rememberButtons() {
        previousA = gamepad.a;
        previousX = gamepad.x;
        previousY = gamepad.y;
    }

    @Override
    public void initialize() {
        rememberButtons();
    }

    @Override
    public void execute() {
        double front = 0;
        double back = 0;

        if (gamepad.left_bumper) {
            front = -Intake.REVERSE_POWER;
        } else if (gamepad.left_trigger > 0.5) {
            front = Intake.INTAKE_POWER;
        }
        if (gamepad.right_bumper) {
            back = -Intake.REVERSE_POWER;
        } else if (gamepad.right_trigger > 0.5) {
            back = Intake.INTAKE_POWER;
        }
        if (gamepad.b) {
            intake.stop();
        } else {
            intake.setMotors(front, back);
        }
        if (gamepad.x && !previousX) {
            intake.cycleRails();
        }
        if (gamepad.dpad_up) {
            intake.rampUp();
        } else if (gamepad.dpad_down) {
            intake.rampDown();
        }
        if (gamepad.a && !previousA) {
            intake.cyclePivot();
        }
        if (gamepad.y && !previousY) {
            intake.resetPossessionEstimate();
        }
        rememberButtons();
    }

    @Override
    public void end(boolean interrupted) {
        intake.stop();
    }
}