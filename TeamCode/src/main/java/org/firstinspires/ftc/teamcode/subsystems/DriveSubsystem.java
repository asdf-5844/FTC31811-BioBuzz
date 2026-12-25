package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import java.util.Objects;

/**
 * Shared command requirement for manual drive and Pedro Pathing.
 * Construct only one drive subsystem for the robot in an OpMode. If a follower
 * is attached, this subsystem alone updates it; do not also call follower.update().
 * Call stop() during OpMode cleanup, including after a completed end hold.
 */
public abstract class DriveSubsystem extends SubsystemBase {
    private Follower follower;
    private boolean updateFollower;
    private boolean followerUpdated;

    /**
     * Attach a configured follower controlling the same drive motors.
     * Configure Pedro's drivetrain and Pinpoint localizer before calling this.
     */
    public final void attachFollower(Follower configuredFollower) {
        if (follower != null) {
            throw new IllegalStateException("A Pedro follower is already attached");
        }
        follower = Objects.requireNonNull(configuredFollower, "configuredFollower");
    }

    @Override
    public final void periodic() {
        if (updateFollower) {
            follower.update();
            followerUpdated = true;
        }
    }

    /**
     * Uses SolversLib's Pedro path completion logic. The same drive subsystem must
     * also be required by manual drive commands to prevent competing motor writes.
     * A requested end hold continues until manual drive or stop() is called.
     */
    public final CommandBase followPath(Path path, boolean holdEnd) {
        if (follower == null) {
            throw new IllegalStateException("Attach a configured Pedro follower first");
        }
        final FollowPathCommand pathCommand =
                new FollowPathCommand(follower, Objects.requireNonNull(path, "path"), holdEnd);
        return new CommandBase() {
            {
                addRequirements(DriveSubsystem.this);
            }

            @Override
            public void initialize() {
                followerUpdated = false;
                updateFollower = true;
                boolean previousHoldEnd = follower.holdEnd.get();
                try {
                    pathCommand.initialize();
                } catch (RuntimeException e) {
                    follower.holdEnd.set(previousHoldEnd);
                    stop();
                    throw e;
                }
            }

            @Override
            public void execute() {
                pathCommand.execute();
            }

            @Override
            public boolean isFinished() {
                // Buttons are polled after periodic(), so wait for the new path's first update.
                return followerUpdated && pathCommand.isFinished();
            }

            @Override
            public void end(boolean interrupted) {
                try {
                    pathCommand.end(interrupted);
                } finally {
                    // Even a hold-at-end path must stop immediately on interruption.
                    if (interrupted || !holdEnd) {
                        stop();
                    }
                }
            }
        };
    }

    /** End any Pedro hold before applying manual motor powers. */
    protected final void useManualControl() {
        if (updateFollower) {
            follower.stop();
            updateFollower = false;
        }
    }

    /** Immediately stop both the follower and the physical motors. */
    public final void stop() {
        updateFollower = false;
        try {
            if (follower != null) {
                follower.stop();
            }
        } finally {
            stopMotors();
        }
    }

    protected abstract void stopMotors();
}
