
package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import static com.pedropathing.api.Paths.*;

@Autonomous(name = "Drive Forward 1 Foot", group = "Test")
public class driveforward extends OpMode {

    private Follower follower;
    private Path forwardPath;

    @Override
    public void init() {

        follower = Constants.create(hardwareMap);

        Pose start = new Pose(0, 0, 0);
        Pose end = new Pose(0, 12, 0);

        follower.setPose(start);

        forwardPath = line(start, end).constant(start);
    }

    @Override
    public void start() {
        follower.follow(forwardPath);
    }

    @Override
    public void loop() {

        follower.update();

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", follower.pose().heading());

        telemetry.addData("Busy", follower.isBusy());

        telemetry.update();
    }
}
