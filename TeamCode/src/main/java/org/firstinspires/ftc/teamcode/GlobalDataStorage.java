package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

public class GlobalDataStorage {
    public static Alliance alliance = Alliance.BLUE;
    public static Pose robotPose;

    public static void savePose(Pose pose) {
        if (pose == null) {
            return;
        }

        if (!Double.isFinite(pose.x())
                || !Double.isFinite(pose.y())
                || !Double.isFinite(pose.heading())) {
            return;
        }

        if (pose.x() == 0 && pose.y() == 0 && pose.heading() == 0) {
            return;
        }

        robotPose = pose;
    }

    public static void reset() {
        alliance = Alliance.BLUE;
        robotPose = null;
    }
}