package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.PwmControl;

@TeleOp(name = "Turret Tuner", group = "Test")
public class TurretTune extends OpMode {
    private Servo turret;
    private double position = 0.5;

    private double center = Double.NaN;
    private double minimum = Double.NaN;
    private double maximum = Double.NaN;

    private boolean previousLeft;
    private boolean previousRight;
    private boolean previousX;
    private boolean previousA;
    private boolean previousB;
    private boolean previousY;

    private boolean enabled = false;

    @Override
    public void init() {
        turret = hardwareMap.get(Servo.class, "turret1");
        turret.setDirection(Servo.Direction.FORWARD);
        telemetry.addData("Status", "Press START, then X to enable");
    }

    @Override
    public void loop() {
        double step = 0.002;

        if (gamepad1.right_bumper) {
            step = 0.005;
        }

        if (gamepad1.x && !previousX) {
            enabled = true;
            turret.setPosition(position);
        }

        if (enabled) {
            if (gamepad1.dpad_left && !previousLeft) {
                position -= step;
            }

            if (gamepad1.dpad_right && !previousRight) {
                position += step;
            }

            position = Math.round(position * 1000) / 1000.0;
            position = Math.max(0, Math.min(1, position));

            turret.setPosition(position);

            if (gamepad1.a && !previousA) {
                center = position;
            }

            if (gamepad1.b && !previousB) {
                minimum = position;
            }

            if (gamepad1.y && !previousY) {
                maximum = position;
            }
        }

        previousLeft = gamepad1.dpad_left;
        previousRight = gamepad1.dpad_right;
        previousX = gamepad1.x;
        previousA = gamepad1.a;
        previousB = gamepad1.b;
        previousY = gamepad1.y;

        telemetry.addData("Enabled", enabled);
        telemetry.addData("Position", position);
        telemetry.addData("Step", step);

        telemetry.addData("Center (A)", center);
        telemetry.addData("Minimum (B)", minimum);
        telemetry.addData("Maximum (Y)", maximum);

        if (turret instanceof PwmControl) {
            PwmControl.PwmRange range = ((PwmControl) turret).getPwmRange();
            double pwm = range.usPulseLower
                    + position * (range.usPulseUpper - range.usPulseLower);

            telemetry.addData("Minimum PWM", range.usPulseLower);
            telemetry.addData("Maximum PWM", range.usPulseUpper);
            telemetry.addData("Calculated PWM", pwm);
        }

        telemetry.update();
    }
}