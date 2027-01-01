package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.Alliance;

public class Robot {

    public final Drivetrain drivetrain;
    public final Intake intake;
    public final Shooter shooter;
    public final Turret turret;

    public final GoBildaPinpointDriver pinpoint;

    private boolean startPoseSet;

    public Robot(HardwareMap hardwareMap) {

        pinpoint = hardwareMap.get(
                GoBildaPinpointDriver.class, "pinpoint"
        );

        drivetrain = new Drivetrain(hardwareMap);
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
        turret = new Turret(hardwareMap);
    }

    public void configurePinpoint() {

        startPoseSet = false;

        pinpoint.setOffsets(
                GlobalConstants.PINPOINT_X_OFFSET_MM,
                GlobalConstants.PINPOINT_Y_OFFSET_MM,
                DistanceUnit.MM
        );

        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
        );

        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );

        pinpoint.resetPosAndIMU();
    }

    public void update() {
        pinpoint.update();
    }

    public void setStartPoseOnce(double x, double y, double headingDegrees) {

        if (startPoseSet || pinpoint.getDeviceStatus()
                != GoBildaPinpointDriver.DeviceStatus.READY) {
            return;
        }

        pinpoint.setPosition(
                new Pose2D(DistanceUnit.INCH, x, y, AngleUnit.DEGREES, headingDegrees
                )
        );

        startPoseSet = true;
    }

    public boolean poseReady() {
        return startPoseSet && pinpoint.getDeviceStatus()
                == GoBildaPinpointDriver.DeviceStatus.READY;
    }

    public double getHiveDistance(Alliance alliance) {

        if (!poseReady() || alliance == null) {
            return Double.NaN;
        }

        Pose2D pose = pinpoint.getPosition();

        double robotX = pose.getX(DistanceUnit.INCH);
        double robotY = pose.getY(DistanceUnit.INCH);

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
        } else {
            if (robotY > GlobalConstants.CENTER_LINE) {
                goalX = GlobalConstants.redScoringX;
                goalY = GlobalConstants.redScoringY;
            } else {
                goalX = GlobalConstants.redAudienceX;
                goalY = GlobalConstants.redAudienceY;
            }
        }

        double dx = goalX - robotX;
        double dy = goalY - robotY;

        return Math.hypot(dx, dy);
    }

    public void stop() {
        try {
            drivetrain.stop();
        } finally {
            try {
                shooter.requestStop();
            } finally {
                intake.stop();
            }
        }
    }
}