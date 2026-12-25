package org.firstinspires.ftc.teamcode.commands.turret;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.Turret;

import java.util.function.DoubleSupplier;

/** Moves the turret at a controlled rate while the operator holds the stick. */
public class ManualTurretCommand extends CommandBase {
    public static double DEGREES_PER_SECOND = 90.0;
    private static final double STICK_DEADZONE = 0.05;
    private static final double MAX_LOOP_SECONDS = 0.05;

    private final Turret turret;
    private final DoubleSupplier input;
    private long lastUpdateNanos;

    public ManualTurretCommand(Turret turret, DoubleSupplier input) {
        this.turret = turret;
        this.input = input;
        addRequirements(turret);
    }

    @Override
    public void initialize() {
        lastUpdateNanos = System.nanoTime();
    }

    @Override
    public void execute() {
        long now = System.nanoTime();
        double seconds = Math.max(0.0, Math.min((now - lastUpdateNanos) / 1e9, MAX_LOOP_SECONDS));
        lastUpdateNanos = now;

        double stick = input.getAsDouble();
        if (!Double.isFinite(stick) || Math.abs(stick) <= STICK_DEADZONE) {
            return;
        }
        stick = Math.max(-1.0, Math.min(1.0, stick));
        // Clip before setTargetAngle(), which normalizes angles before applying limits.
        double next = turret.getTargetAngle() + stick * DEGREES_PER_SECOND * seconds;
        next = Math.max(Turret.MIN_ANGLE, Math.min(Turret.MAX_ANGLE, next));
        turret.setTargetAngle(next);
    }
}
