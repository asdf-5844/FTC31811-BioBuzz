
package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Constants {

    public static MecanumConfig drivetrainConfig =
            new MecanumConfig(c -> {

                c.frontLeftName.set("FL");
                c.backLeftName.set("BL");
                c.frontRightName.set("FR");
                c.backRightName.set("BR");

                c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
                c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
                c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
                c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);

                c.manualBrakeMode.set(true);
            });

    public static PinpointConfig localizerConfig =
            new PinpointConfig(c -> {

                c.name.set("pinpoint");

                // Original offsets
                c.xPodOffset.set(127.52);
                c.yPodOffset.set(-68.1);
                c.xPodDirection.set(
                        GoBildaPinpointDriver.EncoderDirection.FORWARD);

                c.yPodDirection.set(
                        GoBildaPinpointDriver.EncoderDirection.FORWARD);
            });

    public static ForesightConfig foresightConfig =
            new ForesightConfig(c -> {

                // Heading control
                c.headingFeedback.set(
                        Controller.proportional(1.4));

                // Original velocity limits
                c.maxAchievableForwardVelocity.set(68.42);
                c.maxAchievableStrafeVelocity.set(59.84);
            });

    public static Follower create(HardwareMap hardwareMap) {

        return new Follower(
                new PinpointLocalizer(hardwareMap, localizerConfig),
                new Mecanum(hardwareMap, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}
