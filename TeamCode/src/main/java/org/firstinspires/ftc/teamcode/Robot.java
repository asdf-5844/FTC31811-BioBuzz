package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;

public class Robot {

    public final Drivetrain drivetrain;
    public final Intake intake;
    public final Shooter shooter;
    public final Turret turret;

    public final GoBildaPinpointDriver pinpoint;
    private final HardwareMap hardwareMap;
    private PinpointLocalizer localizer;
    private boolean startPoseSet;

    public Robot(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;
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

        PinpointConfig config = new PinpointConfig(c -> {
            c.name.set("pinpoint");

            c.xPodOffset.set(GlobalConstants.PINPOINT_X_OFFSET_MM);
            c.yPodOffset.set(GlobalConstants.PINPOINT_Y_OFFSET_MM);

            c.offsetUnits.set(DistanceUnit.MM);
            c.globalDistanceUnit.set(DistanceUnit.INCH);

            c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
            c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
            c.resetMode.set(PinpointLocalizer.ResetMode.RESET_AND_RECALIBRATE_IMU);
        });
        localizer = new PinpointLocalizer(hardwareMap, config);
    }

    public void update() {
        localizer.update();
    }

    public Pose pose() {
        return localizer.state().pose();
    }

    public Velocity velocity() {
        return localizer.state().velocity();
    }

    public void setStartPoseOnce(Pose pose) {
        if (startPoseSet || pinpoint.getDeviceStatus()
                != GoBildaPinpointDriver.DeviceStatus.READY) {
            return;
        }

        localizer.setPose(pose);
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

        Pose currentPose = pose();
        Pose target = GlobalConstants.getHive(alliance, currentPose);

        return currentPose.distance(target);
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