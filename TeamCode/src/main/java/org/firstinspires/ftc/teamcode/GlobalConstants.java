package org.firstinspires.ftc.teamcode;
import com.pedropathing.math.Pose;

public class GlobalConstants {
    // Field (IN INCHES)
    public static double blueScoringX = 84, blueScoringY = 86;
    public static double blueAudienceX = 84, blueAudienceY = 56;
    public static double redScoringX = 60, redScoringY = 86;
    public static double redAudienceX = 60, redAudienceY = 56;
    public static double CENTER_LINE = 70.75;

    public static Pose getHive(Alliance alliance, Pose robotPose) {
        if (alliance == Alliance.BLUE) {
            if (robotPose.y() > CENTER_LINE) {
                return new Pose(blueScoringX, blueScoringY);
            } else {
                return new Pose(blueAudienceX, blueAudienceY);
            }
        } else {
            if (robotPose.y() > CENTER_LINE) {
                return new Pose(redScoringX, redScoringY);
            } else {
                return new Pose(redAudienceX, redAudienceY);
            }
        }
    }

    // Positions
    public static Pose TELEOP_START = new Pose(141.5-9, 141.5-7, Math.toRadians(0));
    public static double RELOC_X = 141.5-9;
    public static double RELOC_Y = 141.5-7;
    public static double RELOC_HEADING = 0;

    // Odometry (based on CAD model)
    public static double PINPOINT_X_OFFSET_MM = 88.9;
    public static double PINPOINT_Y_OFFSET_MM = 86.4;
}
