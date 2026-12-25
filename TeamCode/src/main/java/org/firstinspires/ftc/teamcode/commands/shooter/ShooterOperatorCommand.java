package org.firstinspires.ftc.teamcode.commands.shooter;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.Shooter;

import java.util.function.DoubleSupplier;

/**
 * A toggles the flywheel; a new right-trigger press requests one feed cycle.
 * The shooter subsystem checks that the flywheel is ready before opening the gate.
 */
public class ShooterOperatorCommand extends CommandBase {
    public static double FEED_TRIGGER_THRESHOLD = 0.5;

    private final Shooter shooter;
    private final Gamepad gamepad;
    private final DoubleSupplier targetVelocity;
    private boolean spinning;
    private boolean previousToggle;
    private boolean previousFeed;

    public ShooterOperatorCommand(Shooter shooter, Gamepad gamepad, DoubleSupplier targetVelocity) {
        this.shooter = shooter;
        this.gamepad = gamepad;
        this.targetVelocity = targetVelocity;
        addRequirements(shooter);
    }

    @Override
    public void initialize() {
        // A held button must not start or feed the shooter when control resumes.
        spinning = false;
        previousToggle = gamepad.a;
        previousFeed = gamepad.right_trigger > FEED_TRIGGER_THRESHOLD;
        shooter.requestStop();
    }

    @Override
    public void execute() {
        boolean toggle = gamepad.a;
        boolean feed = gamepad.right_trigger > FEED_TRIGGER_THRESHOLD;

        if (toggle && !previousToggle) {
            if (spinning) {
                spinning = false;
                shooter.requestStop();
            } else {
                double velocity = targetVelocity.getAsDouble();
                // Do not start a shooter with an unset or invalid target.
                if (isValidVelocity(velocity)) {
                    spinning = true;
                    shooter.requestSpinUp(velocity);
                }
            }
        } else if (spinning) {
            // The target may change as the robot moves. Stop if it becomes unavailable.
            double velocity = targetVelocity.getAsDouble();
            if (isValidVelocity(velocity)) {
                shooter.setTargetVelocity(velocity);
            } else {
                spinning = false;
                shooter.requestStop();
            }
        }
        if (feed && !previousFeed && spinning) {
            shooter.requestFeed();
        }

        previousToggle = toggle;
        previousFeed = feed;
    }

    /** Whether this command has successfully started the flywheel. */
    public boolean isSpinning() {
        return spinning;
    }

    private static boolean isValidVelocity(double velocity) {
        return velocity > 0.0 && !Double.isInfinite(velocity);
    }

    @Override
    public void end(boolean interrupted) {
        spinning = false;
        shooter.requestStop();
    }
}
