package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.subsystems.Shooter;

@Config
@TeleOp(name = "Custom Flywheel Tuner", group = "Tests")
public class FlywheelTune extends OpMode {

    public DcMotorEx flywheelMotorLeft;
    public DcMotorEx flywheelMotorRight;

    public static double targetVelocity = 0;

    public static double kS = Shooter.KS; // static friction
    public static double kV = Shooter.KV; // feedforward
    public static double kP = Shooter.KP; // proportional

    @Override
    public void init() {

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        flywheelMotorLeft = hardwareMap.get(DcMotorEx.class, "flywheelLeft");
        flywheelMotorRight = hardwareMap.get(DcMotorEx.class, "flywheelRight");
        targetVelocity = 0;

        flywheelMotorLeft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheelMotorRight.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        flywheelMotorLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheelMotorRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        flywheelMotorLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        flywheelMotorRight.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    @Override
    public void loop() {
        double currentVelocity  = flywheelMotorRight.getVelocity();
        double target = targetVelocity;

        if (!Double.isFinite(currentVelocity ) || !Double.isFinite(currentVelocity )
                || !Double.isFinite(target) || target < 0 || target > 2000) {
            target = 0;
        }

        double leftPower = Shooter.calculatePower(target, currentVelocity , kS, kV, kP);
        double rightPower = Shooter.calculatePower(target, currentVelocity , kS, kV, kP);

        flywheelMotorLeft.setPower(leftPower);
        flywheelMotorRight.setPower(rightPower);

        telemetry.addData("Target ticks/s", target);
        telemetry.addData("Current ticks/s", currentVelocity);
        telemetry.addData("Error", target - currentVelocity);
        telemetry.addData("Left power", leftPower);
        telemetry.addData("Right power", rightPower);

        telemetry.update();
    }

    @Override
    public void stop() {
        targetVelocity = 0;
        flywheelMotorLeft.setPower(0);
        flywheelMotorRight.setPower(0);
    }
}