package org.firstinspires.ftc.teamcode.commands.turret;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.Alliance;

import java.util.function.Supplier;

public class AutoAimCommand extends CommandBase {
    private final Robot robot;
    private final Supplier<Alliance> alliance;
    private String status = "Waiting";

    public AutoAimCommand(Robot robot, Supplier<Alliance> alliance) {
        this.robot = robot;
        this.alliance = alliance;

        addRequirements(robot.turret);
    }

    public String getStatus() {
        return status;
    }

    @Override
    public void execute() {
        if (!robot.poseReady()) {
            status = "Holding - check Pinpoint";
            return;
        }

        Pose2D pose = robot.pinpoint.getPosition();

        double x = pose.getX(DistanceUnit.INCH);
        double y = pose.getY(DistanceUnit.INCH);
        double heading = pose.getHeading(AngleUnit.DEGREES);

        double angle = robot.turret.autoAim(alliance.get(), x, y, heading);

        if (!Double.isFinite(x) || !Double.isFinite(y)
                || !Double.isFinite(angle) || angle < Turret.MIN_ANGLE
                || angle > Turret.MAX_ANGLE
                || Math.abs(angle - robot.turret.getTargetAngle()) > 180) {
            status = "Holding - check pose or turn chassis";
            return;
        }

        robot.turret.setTargetAngle(angle);

        status = "Tracking";
    }
}