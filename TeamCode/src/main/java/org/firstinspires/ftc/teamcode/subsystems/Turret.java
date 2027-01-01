package org.firstinspires.ftc.teamcode.subsystems;

import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.GlobalConstants;
import org.firstinspires.ftc.teamcode.Alliance;

import com.pedropathing.math.Pose;
import static com.pedropathing.utils.Angle.normalizeSigned;

public class Turret extends SubsystemBase {
    private final Servo turret;
    private double targetAngle = 0;

    private static final double SERVO_RANGE = 350.0;
    public static final double SERVO_CENTER = 0.167;
    public static final double SERVO_MIN = 0.040;
    public static final double SERVO_MAX = 0.625;
    public static final double MIN_ANGLE =
            (SERVO_MIN - SERVO_CENTER) * SERVO_RANGE;
    public static final double MAX_ANGLE =
            (SERVO_MAX - SERVO_CENTER) * SERVO_RANGE;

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
        position = Math.max(SERVO_MIN, Math.min(SERVO_MAX, position));
        turret.setPosition(position);
    }

    public double autoAim(Alliance alliance, Pose robotPose) {
        Pose target = GlobalConstants.getHive(alliance, robotPose);

        double dx = target.x() - robotPose.x();
        double dy = target.y() - robotPose.y();
        double angleToHive = Math.atan2(dy, dx);

        double turretAngle = normalizeSigned(
                angleToHive - robotPose.heading() + Math.PI
        );

        return Math.toDegrees(turretAngle);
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