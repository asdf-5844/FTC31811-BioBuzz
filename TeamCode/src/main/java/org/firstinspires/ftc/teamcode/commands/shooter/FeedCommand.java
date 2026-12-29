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
    private static final double FEED_WINDOW_SECONDS = 2.0;

    private double transferStartsAt;
    private boolean feeding;
    private boolean paused;

    public FeedCommand(Shooter shooter, Intake intake) {
        this.shooter = shooter;
        this.intake = intake;
        addRequirements(shooter, intake);
    }

    @Override
    public void initialize() {
        intake.stop();
        paused = false;
        feeding = shooter.beginFeed();
        timer.reset();
        transferStartsAt = GATE_DELAY_SECONDS;
    }

    @Override
    public void execute() {
        double now = timer.seconds();

        if (!feeding || now >= FEED_WINDOW_SECONDS
                || shooter.getState() != Shooter.ShooterState.FEEDING) {
            feeding = false;
            return;
        }

        if (!shooter.atSpeed()) {
            intake.stop();
            shooter.setFeedGate(false);
            paused = true;
            return;
        }

        if (paused) {
            shooter.setFeedGate(true);
            transferStartsAt = timer.seconds() + GATE_DELAY_SECONDS;
            paused = false;
        }

        if (now >= transferStartsAt) {
            intake.intakeBoth();
        }
    }

    @Override
    public boolean isFinished() {
        return !feeding;
    }

    @Override
    public void end(boolean interrupted) {
        try {
            intake.stop();
        } finally {
            shooter.finishFeed();
        }
    }
}