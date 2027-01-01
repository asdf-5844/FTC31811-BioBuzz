package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

// general static class for passing data between OpModes
public class GlobalDataStorage {
    public static Alliance alliance = Alliance.BLUE;
    public static Pose2D robotPose;

    public static void savePose(double x, double y, double headingDegrees) {
        if (!Double.isFinite(x)
                || !Double.isFinite(y)
                || !Double.isFinite(headingDegrees)) {
            return;
        }
        // there's been a bug in pedro
        if (x == 0 && y == 0 && headingDegrees == 0) {
            return;
        }

        robotPose = new Pose2D(DistanceUnit.INCH, x, y,
                AngleUnit.DEGREES, headingDegrees);
    }

    public static void reset() {
        alliance = Alliance.BLUE;
        robotPose = null;
    }
}