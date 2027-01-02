package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.PwmControl;

@TeleOp(name = "Servo Centering", group = "Tests")
public class TurretServoCalibration extends LinearOpMode {

    private ServoImplEx turret1;
    // private ServoImplEx turret2;
    private double position1 = 0.5;
    private double position2 = 0.5;
    private int selectedServo = 1;
    private boolean previousX = false;
    private boolean previousY = false;
    private boolean previousA = false;
    private boolean previousB = false;
    private boolean previousUp = false;
    private boolean previousDown = false;

    @Override
    public void runOpMode() {
        turret1 = hardwareMap.get(ServoImplEx.class, "turret1");
        // turret2 = hardwareMap.get(ServoImplEx.class, "turret2");

        PwmControl.PwmRange range =
                new PwmControl.PwmRange(500, 2500);

        turret1.setPwmRange(range);
        // turret2.setPwmRange(range);

        // Use physical direction for individual calibration.
        turret1.setDirection(Servo.Direction.FORWARD);
        // turret2.setDirection(Servo.Direction.FORWARD);

        // Do not command movement during initialization.
        turret1.setPwmDisable();
        // turret2.setPwmDisable();

        telemetry.addLine("Disconnect gears before calibration.");
        telemetry.addLine("X = Servo 1, Y = Servo 2");
        telemetry.addLine("A = Center selected servo");
        telemetry.addLine("B = Disable selected servo PWM");
        telemetry.addLine("D-pad Up/Down = Adjust position");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            return;
        }

        while (opModeIsActive()) {
            boolean x = gamepad1.x;
            boolean y = gamepad1.y;
            boolean a = gamepad1.a;
            boolean b = gamepad1.b;
            boolean up = gamepad1.dpad_up;
            boolean down = gamepad1.dpad_down;

            if (x && !previousX) {
                selectedServo = 1;
            }

            if (y && !previousY) {
                selectedServo = 2;
            }

            ServoImplEx selected;
            /*
            if (selectedServo == 1) {
                selected = turret1;
            } else {
                selected = turret2;
            }
            */
            selected = turret1;

            double position;
            if (selectedServo == 1) {
                position = position1;
            } else {
                position = position2;
            }

            double step;
            if (gamepad1.right_bumper) {
                step = 0.01;
            } else {
                step = 0.001;
            }

            boolean commandPosition = false;

            if (a && !previousA) {
                position = 0.5;
                commandPosition = true;
            }

            if (up && !previousUp) {
                position += step;
                commandPosition = true;
            }

            if (down && !previousDown) {
                position -= step;
                commandPosition = true;
            }

            position = Math.max(0.0, Math.min(1.0, position));

            if (commandPosition) {
                selected.setPosition(position);
                selected.setPwmEnable();
            }

            if (b && !previousB) {
                selected.setPwmDisable();
            }

            if (selectedServo == 1) {
                position1 = position;
            } else {
                position2 = position;
            }

            telemetry.addData("Selected Servo", selectedServo);
            telemetry.addData("Servo 1 Position", "%.4f", position1);
            telemetry.addData("Servo 2 Position", "%.4f", position2);
            telemetry.addData("Servo 1 PWM", turret1.isPwmEnabled() ? "ON" : "OFF");
            // telemetry.addData("Servo 2 PWM", turret2.isPwmEnabled() ? "ON" : "OFF");
            telemetry.addData("Step", step);
            telemetry.addLine("A = 0.500 center");
            telemetry.addLine("B = disable selected servo");
            telemetry.addLine("X/Y = select servo");

            telemetry.update();

            previousX = x;
            previousY = y;
            previousA = a;
            previousB = b;
            previousUp = up;
            previousDown = down;
            sleep(20);
        }
        turret1.setPwmDisable();
        // turret2.setPwmDisable();
    }
}
