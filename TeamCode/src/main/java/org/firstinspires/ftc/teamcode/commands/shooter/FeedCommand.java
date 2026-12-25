package org.firstinspires.ftc.teamcode.commands.shooter;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

public class FeedCommand extends CommandBase {

    private final Shooter shooter;
    private final Intake intake;
    private final ElapsedTime timer = new ElapsedTime();
    private static final double FEED_SECONDS = 1.0;
    private boolean feeding;
    private boolean paused;

    public FeedCommand(Shooter shooter, Intake intake) {
        this.shooter = shooter;
        this.intake = intake;
        addRequirements(shooter, intake);
    }

    @Override
    public void initialize() {
        paused = false;
        feeding = shooter.beginFeed();
        if (feeding) {
            intake.intakeBoth();
            timer.reset();
        }
    }

    @Override
    public void execute() {

        if (timer.seconds() >= FEED_SECONDS
                || shooter.getState() != Shooter.ShooterState.FEEDING) {
            feeding = false;
            return;
        }

        if (!shooter.atSpeed() && !paused) {
            shooter.setFeedGate(false);
            intake.stop();

            paused = true;

        } else if (shooter.atSpeed() && paused) {
            shooter.setFeedGate(true);
            intake.intakeBoth();
            paused = false;
        }
    }

    @Override
    public boolean isFinished() {
        return !feeding;
    }

    @Override
    public void end(boolean interrupted) {
        try {
            shooter.finishFeed();
        } finally {
            intake.stop();
        }
    }
}