package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.skeletonarmy.marrow.weaver.PathConfig;
import com.skeletonarmy.marrow.weaver.PathResult;
import com.skeletonarmy.marrow.weaver.PedroPathingConverter;
import com.skeletonarmy.marrow.weaver.Weaver;
import com.skeletonarmy.marrow.zones.CircleZone;
import com.skeletonarmy.marrow.zones.Point;

import java.util.ArrayList;
import java.util.List;

public class Autodrivepollen {
    @Autonomous(name = "Auto Drive To Nectar & Pollen")
    public static class Autotopollen extends OpMode {

        private Follower follower;
        private Limelight3A limelight;

        private static final double CAMERA_HEIGHT_INCHES = 12.0;
        // Downward pitch angle of the camera from horizontal (in degrees, negative = pointing down)
        private static final double CAMERA_PITCH_DEGREES = -25.0;
        // Forward/side offset of the camera from the robot's center (in inches)
        private static final double CAMERA_FORWARD_OFFSET = 6.0;
        private static final double CAMERA_LEFT_OFFSET = 0.0;

        // --- BIOBUZZ GAME PIECE RADII (INCHES) ---
        // Pollen is ~2.8 in. diameter (1.4 in. radius); Nectar is ~3.6 in. diameter (1.8 in. radius)
        private static final double POLLEN_RADIUS_INCHES = 1.4;
        private static final double NECTAR_RADIUS_INCHES = 1.8;

        // Set to "red_nectar" or "blue_nectar" to match your neural network labels & alliance
        private static final String ALLIANCE_NECTAR_LABEL = "red_nectar";
        private static final String POLLEN_LABEL = "pollen";

        @Override
        public void init() {
            limelight = hardwareMap.get(Limelight3A.class, "limelight");
            limelight.pipelineSwitch(0); // Neural Network Detector pipeline index
            limelight.start();

            follower = Constants.create(hardwareMap);
            follower.setPose(new Pose(72, 72, 0));
            follower.update(); // Ensures pose is registered before start()

            Weaver.setConfig(new PathConfig()
                    .intakeWidth(8.0)
                    .robotWidth(16.0)
                    .robotHeight(16.0));
        }

        @Override
        public void init_loop() {
            // Preview detected targets on Driver Station telemetry before pressing Start
            List<Point> preview = getFieldTargetsFromLimelight();
            telemetry.addData("Targets Found", preview.size());
            for (int i = 0; i < preview.size(); i++) {
                telemetry.addData("Target " + i, String.format("(%.1f, %.1f)", preview.get(i).getX(), preview.get(i).getY()));
            }
            telemetry.update();
        }

        @Override
        public void start() {
            List<Point> detectedTargets = getFieldTargetsFromLimelight();

            if (!detectedTargets.isEmpty()) {
                Pose currentPose = follower.pose();
                PathResult result = Weaver.builder()
                        .start(new Point(currentPose.x(), currentPose.y(), currentPose.heading()))
                        .addObstacle(new CircleZone(new Point(90, 60), 6))
                        .targets(detectedTargets)
                        .maxTargets(4)
                        .build();

                follower.follow(PedroPathingConverter.toPath(result));
            }
        }

        @Override
        public void loop() {
            follower.update();

            // Optional: If the path finishes and you want to scan again for remaining Pollen/Nectar
            if (follower.mode() == Follower.Mode.HOLD || follower.mode() == Follower.Mode.IDLE) {
                telemetry.addData("Status", "Path Complete");
            }
            telemetry.addData("X", follower.pose().x());
            telemetry.addData("Y", follower.pose().y());
            telemetry.update();
        }

        @Override
        public void stop() {
            if (limelight != null) {
                limelight.stop();
            }
        }

        private List<Point> getFieldTargetsFromLimelight() {
            List<Point> targets = new ArrayList<>();
            LLResult result = limelight.getLatestResult();

            if (result == null || !result.isValid()) {
                return targets;
            }

            Pose robotPose = follower.pose();
            double robotX = robotPose.x();
            double robotY = robotPose.y();
            double robotHeadingRad = robotPose.heading(); // Pedro Pathing heading is in radians

            for (LLResultTypes.DetectorResult detection : result.getDetectorResults()) {
                String className = detection.getClassName().toLowerCase();
                double targetRadius;

                // Filter specifically for Pollen and your alliance's Nectar
                if (className.contains(POLLEN_LABEL)) {
                    targetRadius = POLLEN_RADIUS_INCHES;
                } else if (className.contains(ALLIANCE_NECTAR_LABEL)) {
                    targetRadius = NECTAR_RADIUS_INCHES;
                } else {
                    continue; // Ignore opposing Nectar or unrecognized objects
                }

                // Filter out low-confidence detections
                if (detection.getConfidence() < 0.60) {
                    continue;
                }

                double tx = detection.getTargetXDegrees(); // Horizontal angle (+ right, - left in Limelight)
                double ty = detection.getTargetYDegrees(); // Vertical angle (+ up, - down)

                // 1. Calculate ground distance from camera lens to center of the ball
                double totalPitchRad = Math.toRadians(CAMERA_PITCH_DEGREES + ty);
                // Prevent division by zero or invalid upward rays
                if (totalPitchRad >= -0.02) {
                    continue;
                }

                double heightDiff = CAMERA_HEIGHT_INCHES - targetRadius;
                double forwardDistFromCamera = heightDiff / Math.tan(-totalPitchRad);

                // 2. Calculate lateral offset (negate tx because +X in Pedro is forward, +Y is left)
                double lateralDistFromCamera = -forwardDistFromCamera * Math.tan(Math.toRadians(tx));

                // 3. Convert to robot-centric coordinates
                double robotRelX = CAMERA_FORWARD_OFFSET + forwardDistFromCamera;
                double robotRelY = CAMERA_LEFT_OFFSET + lateralDistFromCamera;

                // 4. Rotate and translate into Pedro Pathing field coordinates (inches)
                double fieldX = robotX + (robotRelX * Math.cos(robotHeadingRad) - robotRelY * Math.sin(robotHeadingRad));
                double fieldY = robotY + (robotRelX * Math.sin(robotHeadingRad) + robotRelY * Math.cos(robotHeadingRad));

                // Keep points strictly inside the 144x144 inch FTC field
                if (fieldX > 4 && fieldX < 140 && fieldY > 4 && fieldY < 140) {
                    targets.add(new Point(fieldX, fieldY));
                }
            }

            return targets;
        }
    }
}
