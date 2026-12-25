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
@TeleOp(name = "Custom Flywheel Tuner", group = "Test")
public class FlywheelTune extends OpMode {

    public DcMotorEx flywheelMotorLeft;
    public DcMotorEx flywheelMotorRight;

    public static double targetVelocity = 0;

    public static double kS = Shooter.KS;
    public static double kV = Shooter.KV;
    public static double kP = Shooter.KP;

    @Override
    public void init() {

        telemetry = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry()
        );

        flywheelMotorLeft = hardwareMap.get(
                DcMotorEx.class, "flywheelLeft");

        flywheelMotorRight = hardwareMap.get(
                DcMotorEx.class, "flywheelRight");

        targetVelocity = 0;

        flywheelMotorLeft.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        flywheelMotorRight.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        flywheelMotorLeft.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        flywheelMotorRight.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        flywheelMotorLeft.setDirection(
                DcMotorSimple.Direction.REVERSE);

        flywheelMotorRight.setDirection(
                DcMotorSimple.Direction.FORWARD);
    }

    @Override
    public void loop() {

        double left = flywheelMotorLeft.getVelocity();
        double right = flywheelMotorRight.getVelocity();

        double target = targetVelocity;

        if (!Double.isFinite(left)
                || !Double.isFinite(right)
                || !Double.isFinite(target)
                || target < 0
                || target > 2000) {

            target = 0;
        }

        double leftPower = Shooter.calculatePower(target, left, kS, kV, kP);
        double rightPower = Shooter.calculatePower(target, right, kS, kV, kP);

        flywheelMotorLeft.setPower(leftPower);
        flywheelMotorRight.setPower(rightPower);

        telemetry.addData("Target ticks/s", target);

        telemetry.addData("Left ticks/s", left);
        telemetry.addData("Right ticks/s", right);

        telemetry.addData("Left error", target - left);
        telemetry.addData("Right error", target - right);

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