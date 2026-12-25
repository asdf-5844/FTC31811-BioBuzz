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

    private final ElapsedTime feedTimer = new ElapsedTime();

    private double targetVelocity = 0;
    private double velocityTolerance = 50;

    public double gateClosed = 0.0;
    public double gateOpen = 0.5;
    private double feedTime = 1.0;
    private double gateOpenDelay = 0.25;

    private double kP = 0.0008;
    private double kS = 0.01;
    private double kV = 0.00036;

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

        gate.setPosition(gateClosed);
    }

    private void updateFlywheelController() {
        if (targetVelocity <= 0) {
            flywheelMotorLeft.setPower(0);
            flywheelMotorRight.setPower(0);
            return;
        }

        double currentVelocity = getLeftVelocity();
        double error = targetVelocity - currentVelocity;

        double output = kS + kV * targetVelocity + kP * error;

        output = Range.clip(output, 0.0, 1.0);

        flywheelMotorLeft.setPower(output);
        flywheelMotorRight.setPower(output);
    }

    public void setTargetVelocity(double velocity) {
        targetVelocity = Math.max(0, velocity);
    }

    public void requestSpinUp(double velocity) {
        setTargetVelocity(velocity);

        if (state == ShooterState.IDLE || (state == ShooterState.READY && !atSpeed())) {
            state = ShooterState.SPINNING_UP;
        }
    }

    /** Immediately stop the flywheels and close the gate, even on interruption. */
    public void requestStop() {
        state = ShooterState.IDLE;
        flywheelMotorLeft.setPower(0);
        flywheelMotorRight.setPower(0);
        gate.setPosition(gateClosed);
    }

    public void requestFeed() {
        if (state == ShooterState.READY && atSpeed()) {
            gate.setPosition(gateOpen);
            feedTimer.reset();
            state = ShooterState.FEEDING;
        }
    }

    @Override
    public void periodic() {
        update();
    }

    public void update() {
        switch (state) {

            case IDLE:
                flywheelMotorLeft.setPower(0);
                flywheelMotorRight.setPower(0);
                gate.setPosition(gateClosed);
                stateLight.blue();
                break;

            case SPINNING_UP:
                updateFlywheelController();
                gate.setPosition(gateClosed);
                stateLight.azure();

                if (atSpeed()) {
                    state = ShooterState.READY;
                }
                break;

            case READY:
                updateFlywheelController();
                gate.setPosition(gateClosed);
                stateLight.green();

                if (!atSpeed()) {
                    state = ShooterState.SPINNING_UP;
                }
                break;

            case FEEDING:
                updateFlywheelController();
                stateLight.orange();

                if (feedTimer.seconds() >= feedTime) {
                    gate.setPosition(gateClosed);

                    if (atSpeed()) {
                        state = ShooterState.READY;
                    } else {
                        state = ShooterState.SPINNING_UP;
                    }
                } else {
                    gate.setPosition(gateOpen);
                }
                break;
        }
    }

    public boolean atSpeed() {
        return targetVelocity > 0 && Math.abs(targetVelocity - getLeftVelocity()) <= velocityTolerance;
    }

    public double getLeftVelocity() {
        return Math.abs(flywheelMotorLeft.getVelocity());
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

        setTargetVelocity(velocity);
    }
}