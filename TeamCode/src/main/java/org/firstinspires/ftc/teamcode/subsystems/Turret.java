package org.firstinspires.ftc.teamcode.subsystems;

import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.util.GlobalConstants;
import org.firstinspires.ftc.teamcode.util.Alliance;

public class Turret extends SubsystemBase {
    private final Servo turret;
    private double targetAngle = 0;

    public static final double MIN_ANGLE = -175;
    public static final double MAX_ANGLE = 175;
    private static final double SERVO_RANGE = 350.0;
    public static double SERVO_CENTER = 0.5;

    public Turret(HardwareMap hardwareMap) {
        turret = hardwareMap.get(Servo.class, "turret1");
        turret.setDirection(Servo.Direction.FORWARD);
        setTargetAngle(0);
    }

    public double getTargetAngle() {
        return targetAngle;
    }

    public void setTargetAngle(double angle) {
        if (!Double.isFinite(angle)) {
            return;
        }
        angle = normalizeDegrees(angle);

        angle = Math.max(MIN_ANGLE, Math.min(MAX_ANGLE, angle));

        targetAngle = angle;

        update();
    }

    public void update() {
        double position = SERVO_CENTER + targetAngle / SERVO_RANGE;
        position = Math.max(0.0, Math.min(1.0, position));
        turret.setPosition(position);
    }

    public double autoAim(Alliance alliance, double robotX, double robotY, double robotHeadingDeg) {
        double goalX;
        double goalY;
        if (alliance == Alliance.BLUE) {
            if (robotY > GlobalConstants.CENTER_LINE) {
                goalX = GlobalConstants.blueScoringX;
                goalY = GlobalConstants.blueScoringY;
            } else {
                goalX = GlobalConstants.blueAudienceX;
                goalY = GlobalConstants.blueAudienceY;
            }
        } else if (alliance == Alliance.RED) {
            if (robotY > GlobalConstants.CENTER_LINE) {
                goalX = GlobalConstants.redScoringX;
                goalY = GlobalConstants.redScoringY;
            } else {
                goalX = GlobalConstants.redAudienceX;
                goalY = GlobalConstants.redAudienceY;
            }
        } else {
            return targetAngle;
        }
        double dx = goalX - robotX;
        double dy = goalY - robotY;
        double fieldAngleToGoal = Math.toDegrees(Math.atan2(dy, dx));
        double turretAngle = fieldAngleToGoal - robotHeadingDeg + 180;
        return normalizeDegrees(turretAngle);
    }

    public double normalizeDegrees(double angle) {
        angle = angle % 360.0;

        if (angle > 180) {
            angle -= 360;
        }

        if (angle < -180) {
            angle += 360;
        }

        return angle;
    }

    public void manual(double angle) {
        setTargetAngle(angle);
    }
}