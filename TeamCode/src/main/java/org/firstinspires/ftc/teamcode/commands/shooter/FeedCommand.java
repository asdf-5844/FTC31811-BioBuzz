package org.firstinspires.ftc.teamcode.commands.shooter;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

public class FeedCommand extends CommandBase {

    private final Shooter shooter;
    private final Intake intake;
    private final ElapsedTime timer = new ElapsedTime();

    private static final double GATE_DELAY_SECONDS = 0.25;
    // technically 0.75 seconds of feeding
    private static final double FEED_WINDOW_SECONDS = 1.0;

    private boolean feeding;

    public FeedCommand(Shooter shooter, Intake intake) {
        this.shooter = shooter;
        this.intake = intake;
        addRequirements(shooter, intake);
    }

    @Override
    public void initialize() {
        intake.stop();
        feeding = shooter.beginFeed();
        timer.reset();
    }

    @Override
    public void execute() {
        if (feeding && shooter.getState() == Shooter.ShooterState.FEEDING
                && timer.seconds() >= GATE_DELAY_SECONDS
                && timer.seconds() < FEED_WINDOW_SECONDS) {
            intake.intakeBoth();
        }
    }

    @Override
    public boolean isFinished() {
        return !feeding || timer.seconds() >= FEED_WINDOW_SECONDS
                || shooter.getState() != Shooter.ShooterState.FEEDING;
    }

    @Override
    public void end(boolean interrupted) {
        try {
            intake.stop();
            if (feeding && !interrupted && timer.seconds() >= FEED_WINDOW_SECONDS) {
                intake.resetPossessionEstimate();
            }
        } finally {
            shooter.finishFeed();
        }
    }
}