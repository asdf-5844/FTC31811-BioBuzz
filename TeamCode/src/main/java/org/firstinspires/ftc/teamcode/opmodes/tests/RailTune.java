package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.subsystems.Intake;

@TeleOp(name = "Rail Servo Tuner", group = "Tests")
public class RailTune extends OpMode {
    private Servo front;
    private Servo back;
    private double frontPosition = Intake.FRONT_RAIL_OPEN;
    private double backPosition = Intake.BACK_RAIL_ENGAGED;

    private String frontOpen = "-";
    private String frontEngaged = "-";
    private String backOpen = "-";
    private String backEngaged = "-";

    private boolean frontSelected = true;
    private boolean held = true;

    @Override
    public void init() {
        front = hardwareMap.get(Servo.class, "frontRails");
        back = hardwareMap.get(Servo.class, "backRails");

        telemetry.addData("Rail Tuner", "Press START, then release all buttons");
    }

    @Override
    public void loop() {
        if (gamepad1.dpad_left) {
            frontSelected = true;
        } else if (gamepad1.dpad_right) {
            frontSelected = false;
        }

        double position;
        if (frontSelected) {
            position = frontPosition;
        } else {
            position = backPosition;
        }
        int step;
        if (gamepad1.right_bumper) {
            step = 20;
        } else {
            step = 5;
        }

        boolean pressed = gamepad1.dpad_up || gamepad1.dpad_down
                || gamepad1.x || gamepad1.a || gamepad1.y;

        if (pressed && !held) {
            if (gamepad1.dpad_up || gamepad1.dpad_down) {
                int change;
                if (gamepad1.dpad_up) {
                    change = step;
                } else {
                    change = -step;
                }
                long value = Math.round(position * 1000) + change;
                position = Math.max(0, Math.min(1000, value)) / 1000.0;
            }

            if (frontSelected) {
                frontPosition = position;
                front.setPosition(position);

                if (gamepad1.a) {
                    frontOpen = Double.toString(position);
                } else if (gamepad1.y) {
                    frontEngaged = Double.toString(position);
                }

            } else {
                backPosition = position;
                back.setPosition(position);

                if (gamepad1.a) {
                    backOpen = Double.toString(position);
                } else if (gamepad1.y) {
                    backEngaged = Double.toString(position);
                }
            }
        }
        held = pressed;

        telemetry.addData("Selected", frontSelected ? "FRONT" : "BACK");
        telemetry.addData("Front target", frontPosition);
        telemetry.addData("Back target", backPosition);
        telemetry.addData("Step", step / 1000.0);

        telemetry.addData("D-pad", "Left front, right back, up +, down -");
        telemetry.addData("X", "Apply target");
        telemetry.addData("A / Y", "Record open / engaged");

        telemetry.addData("FRONT_RAIL_OPEN", frontOpen);
        telemetry.addData("FRONT_RAIL_ENGAGED", frontEngaged);
        telemetry.addData("BACK_RAIL_OPEN", backOpen);
        telemetry.addData("BACK_RAIL_ENGAGED", backEngaged);
    }
}