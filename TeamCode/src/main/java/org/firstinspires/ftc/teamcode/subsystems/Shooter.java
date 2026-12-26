package org.firstinspires.ftc.teamcode.subsystems;

import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

public class Shooter extends SubsystemBase {
    public enum ShooterState {
        IDLE, SPINNING_UP, READY, FEEDING
    }
    private ShooterState state = ShooterState.IDLE;

    private final DcMotorEx flywheelMotorLeft;
    private final DcMotorEx flywheelMotorRight;
    public final Servo gate;
    private final RGB stateLight;

    public static final double KP = 0.0008;
    public static final double KS = 0.01;
    public static final double KV = 0.00036;

    private double targetVelocity = 0;
    private double leftVelocity = 0;
    private double rightVelocity = 0;
    private static final double TOLERANCE = 50.0;
    private static final double GATE_CLOSED = 0.0;
    private static final double GATE_OPEN = 0.5;

    public Shooter(HardwareMap hardwareMap) {
        flywheelMotorLeft = hardwareMap.get(DcMotorEx.class, "flywheelLeft");
        flywheelMotorRight = hardwareMap.get(DcMotorEx.class, "flywheelRight");
        gate = hardwareMap.get(Servo.class, "gate");
        stateLight = new RGB(hardwareMap.get(Servo.class, "rgb2"));
        flywheelMotorLeft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheelMotorRight.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        flywheelMotorLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheelMotorRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        flywheelMotorLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        flywheelMotorRight.setDirection(DcMotorSimple.Direction.FORWARD);

        flywheelMotorLeft.setPower(0);
        flywheelMotorRight.setPower(0);

        gate.setPosition(GATE_CLOSED);
    }

    public static double calculatePower(double target, double measured,
                               double kS, double kV, double kP) {
        if (!Double.isFinite(target) || !Double.isFinite(measured)
                || target <= 0 || target > 2800) {
            return 0;
        }
        double error = target - measured;
        double output = kS + kV * target + kP * error;
        if (!Double.isFinite(output)) {
            return 0;
        }
        return Range.clip(output, 0.0, 1.0);
    }


    private void updateFlywheelController() {
        double leftPower = calculatePower(
                targetVelocity, leftVelocity, KS, KV, KP);
        double rightPower = calculatePower(
                targetVelocity, rightVelocity, KS, KV, KP);
        flywheelMotorLeft.setPower(leftPower);
        flywheelMotorRight.setPower(rightPower);
    }

    public void requestSpinUp(double velocity) {
        if (!Double.isFinite(velocity) || velocity <= 0 || velocity > 2000) {
            requestStop();
            return;
        }
        targetVelocity = velocity;
        gate.setPosition(GATE_CLOSED);
        state = ShooterState.SPINNING_UP;
    }

    public void requestStop() {
        state = ShooterState.IDLE;
        targetVelocity = 0;
        gate.setPosition(GATE_CLOSED);
        flywheelMotorLeft.setPower(0);
        flywheelMotorRight.setPower(0);
    }

    public boolean beginFeed() {
        if (state != ShooterState.READY || !atSpeed()) {
            return false;
        }
        state = ShooterState.FEEDING;
        gate.setPosition(GATE_OPEN);
        return true;
    }

    public void setFeedGate(boolean open) {

        if (open && state == ShooterState.FEEDING && atSpeed()) {
            gate.setPosition(GATE_OPEN);
        } else {
            gate.setPosition(GATE_CLOSED);
        }
    }

    public void finishFeed() {
        gate.setPosition(GATE_CLOSED);

        if (state == ShooterState.FEEDING) {

            if (atSpeed()) {
                state = ShooterState.READY;
            } else {
                state = ShooterState.SPINNING_UP;
            }
        }
    }

    @Override
    public void periodic() {
        leftVelocity = flywheelMotorLeft.getVelocity();
        rightVelocity = flywheelMotorRight.getVelocity();
        if (!Double.isFinite(leftVelocity) || !Double.isFinite(rightVelocity)) {
            requestStop();
            return;
        }

        switch (state) {
            case IDLE:
                stateLight.blue();
                break;
            case SPINNING_UP:
                updateFlywheelController();
                stateLight.azure();
                if (atSpeed()) {
                    state = ShooterState.READY;
                }
                break;
            case READY:
                updateFlywheelController();
                stateLight.green();
                if (!atSpeed()) {
                    state = ShooterState.SPINNING_UP;
                }
                break;
            case FEEDING:
                updateFlywheelController();
                stateLight.orange();

                if (!atSpeed()) {
                    gate.setPosition(GATE_CLOSED);
                }
                break;
        }
    }

    public boolean atSpeed() {
        return targetVelocity > 0
                && Math.abs(targetVelocity - leftVelocity) <= TOLERANCE
                && Math.abs(targetVelocity - rightVelocity) <= TOLERANCE;
    }

    public double getLeftVelocity() {
        return leftVelocity;
    }

    public double getRightVelocity() {
        return rightVelocity;
    }

    public double getTargetVelocity() {
        return targetVelocity;
    }

    public ShooterState getState() {
        return state;
    }

    public double getFlywheelSpeed(double distance) {
        // TODO: Recalibrate for fixed hood
        return 7.07817 * distance + 928.14484;
    }

    public void aimForDistance(double distance) {
        double velocity = getFlywheelSpeed(distance);
        velocity = Range.clip(velocity, 1200, 2000);

        if (state != ShooterState.IDLE && state != ShooterState.FEEDING
                && Double.isFinite(velocity)) {
            targetVelocity = velocity;
        }
    }
}