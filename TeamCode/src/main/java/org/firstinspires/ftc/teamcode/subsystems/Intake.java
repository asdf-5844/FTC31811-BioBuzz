package org.firstinspires.ftc.teamcode.subsystems;

import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

public class Intake extends SubsystemBase {
    public enum Side { FRONT, BACK, BOTH }
    public enum Pivot { UP, RECEIVING, DOWN }

    // TUNE
    public static double FRONT_RAIL_OPEN = 0.25, FRONT_RAIL_ENGAGED = 0.50;
    public static double BACK_RAIL_OPEN = 0.80, BACK_RAIL_ENGAGED = 0.50;
    public static double PIVOT_UP = 0.30, PIVOT_RECEIVING = 0.72, PIVOT_DOWN = 0.78;
    public static double RAMP_UP = 0.05, RAMP_DOWN = 0.70;
    public static long RAIL_CLOSE_MS = 350;
    public static double INTAKE_POWER = 1.0, REVERSE_POWER = 0.6;

    private final DcMotorEx frontIntake, backIntake;
    private final Servo frontRails, backRails, intakePivot, flowerRamp;
    private final RGB ballLight;

    private Side route = Side.FRONT;
    private boolean waitingForRails;
    private long railsClosedAt;
    private Pivot pivot = Pivot.UP;
    private boolean movingDown = true;
    private boolean previousA, previousX, previousY;
    private double frontPower = 0.0, backPower = 0.0;

    public Intake(HardwareMap hardwareMap) {
        frontIntake = hardwareMap.get(DcMotorEx.class, "frontIntake");
        backIntake = hardwareMap.get(DcMotorEx.class, "backIntake");
        frontRails = hardwareMap.get(Servo.class, "frontRails");
        backRails = hardwareMap.get(Servo.class, "backRails");
        intakePivot = hardwareMap.get(Servo.class, "intakePivot");
        flowerRamp = hardwareMap.get(Servo.class, "flowerRamp");
        ballLight = new RGB(hardwareMap.get(Servo.class, "rgb1"));

        setupMotor(frontIntake);
        setupMotor(backIntake);
        frontRails.setPosition(FRONT_RAIL_OPEN);
        backRails.setPosition(BACK_RAIL_ENGAGED);
        intakePivot.setPosition(PIVOT_UP);
        flowerRamp.setPosition(RAMP_UP);
        ballLight.off();
    }

    private void setupMotor(DcMotorEx motor) {
        motor.setPower(0);
        motor.setDirection(DcMotor.Direction.REVERSE);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    // Call from the driver command's execute(). Call stop() in end().
    public void handleGamepad(Gamepad pad) {
        double front = 0;
        double back = 0;
        if (pad.left_bumper) {
            front = -REVERSE_POWER;
        } else if (pad.left_trigger > 0.5) {
            front = INTAKE_POWER;
        }
        if (pad.right_bumper) {
            back = -REVERSE_POWER;
        } else if (pad.right_trigger > 0.5) {
            back = INTAKE_POWER;
        }

        if (pad.b) {
            stop();
        } else {
            setMotors(front, back);
        }
        if (pad.x && !previousX) {
            cycleRails();
        }
        previousX = pad.x;

        if (pad.dpad_up) {
            flowerRamp.setPosition(RAMP_UP);
        } else if (pad.dpad_down) {
            flowerRamp.setPosition(RAMP_DOWN);
        }
        if (pad.a && !previousA) {
            cyclePivot();
        }
        if (pad.y && !previousY) {
            resetPossessionEstimate();
        }
        previousA = pad.a;
        previousY = pad.y;
    }

    public void cyclePivot() {
        switch (pivot) {
            case UP:
                pivot = Pivot.RECEIVING;
                intakePivot.setPosition(PIVOT_RECEIVING);
                movingDown = true;
                break; // exit the switch after every pivot
            case RECEIVING:
                if (movingDown) {
                    pivot = Pivot.DOWN;
                    intakePivot.setPosition(PIVOT_DOWN);
                } else {
                    pivot = Pivot.UP;
                    intakePivot.setPosition(PIVOT_UP);
                }
                break;
            case DOWN:
                pivot = Pivot.RECEIVING;
                intakePivot.setPosition(PIVOT_RECEIVING);
                movingDown = false;
                break;
        }
    }
    // setMotors(frontPower, backPower)
    public void intakeBoth() {
        setMotors(INTAKE_POWER, INTAKE_POWER);
    }
    public void syncButtons(Gamepad pad) {
        previousX = pad.x;
        previousA = pad.a;
        previousY = pad.y;
    }
    public void intakeFront() {
        setMotors(INTAKE_POWER, backPower);
    }
    public void intakeBack() {
        setMotors(frontPower, INTAKE_POWER);
    }
    public void reverseFront() {
        setMotors(-REVERSE_POWER, backPower);
    }
    public void reverseBack() {
        setMotors(frontPower, -REVERSE_POWER);
    }

    public void stop() {
        setMotors(0, 0);
    }

    private void setMotors(double front, double back) {
        if (front == frontPower && back == backPower) {
            return;
        }
        frontIntake.setPower(front);
        backIntake.setPower(back);
        frontPower = front;
        backPower = back;
        motorStartedAt = System.nanoTime();
        resetSamples();
    }

    public void cycleRails() {
        // Engage currently open rails first
        if (!waitingForRails) {
            if (route != Side.BACK)
                frontRails.setPosition(FRONT_RAIL_ENGAGED);

            if (route != Side.FRONT)
                backRails.setPosition(BACK_RAIL_ENGAGED);
        }
        // Cycle through configurations
        if (route == Side.FRONT)
            route = Side.BACK;
        else if (route == Side.BACK)
            route = Side.BOTH;
        else
            route = Side.FRONT;

        railsClosedAt = System.nanoTime();
        waitingForRails = true;

        resetSamples();
    }

    // SolversLib calls this once per scheduler loop. No sleep or motor pause.
    @Override
    public void periodic() {
        if (waitingForRails && elapsedMs(railsClosedAt) >= RAIL_CLOSE_MS) {
            if (route != Side.BACK)
                frontRails.setPosition(FRONT_RAIL_OPEN);
            if (route != Side.FRONT)
                backRails.setPosition(BACK_RAIL_OPEN);
            waitingForRails = false;
        }

        updatePossessionEstimate();
        updateLight();
    }

    // Current is only an estimate for the light. Calibrate with 0-4 pollen.
    public static double ONE_BALL_AMPS = 2.0, TWO_BALL_AMPS = 3.5, THREE_BALL_AMPS = 5.0, FOUR_BALL_AMPS = 6.5;
    public static double CURRENT_FILTER_ALPHA = 0.15;
    public static long CURRENT_STARTUP_MS = 300, COUNT_STABLE_MS = 250;
    private long motorStartedAt, candidateSince;
    private double filteredCurrent = Double.NaN;
    private int candidate = -1, estimatedBallCount = -1, lastLightColor = 0;
    private boolean estimateLive;

    public double getFrontCurrent() {
        return frontIntake.getCurrent(CurrentUnit.AMPS);
    }
    public double getBackCurrent() {
        return backIntake.getCurrent(CurrentUnit.AMPS);
    }
    public double getCurrent() {
        return getFrontCurrent() + getBackCurrent();
    }

    private void updatePossessionEstimate() {
        // Ignore startup spikes and reverse. Keep the last count when stopped.
        if (frontPower < 0 || backPower < 0) {
            return;
        }
        if (frontPower == 0 && backPower == 0) {
            return;
        }
        if (waitingForRails || elapsedMs(motorStartedAt) < CURRENT_STARTUP_MS) {
            return;
        }

        double amps = getCurrent();
        if (Double.isNaN(amps) || Double.isInfinite(amps) || amps < 0) {
            resetSamples();
            return;
        }
        if (Double.isNaN(filteredCurrent)) {
            filteredCurrent = amps;
        } else {
            filteredCurrent += CURRENT_FILTER_ALPHA * (amps - filteredCurrent);
        }

        int count;

        if (filteredCurrent >= FOUR_BALL_AMPS) {
            count = 4;
        } else if (filteredCurrent >= THREE_BALL_AMPS) {
            count = 3;
        } else if (filteredCurrent >= TWO_BALL_AMPS) {
            count = 2;
        } else if (filteredCurrent >= ONE_BALL_AMPS) {
            count = 1;
        } else {
            count = 0;
        }

        if (count != candidate) {
            candidate = count;
            candidateSince = System.nanoTime();
            estimateLive = false;
        } else if (elapsedMs(candidateSince) >= COUNT_STABLE_MS) {
            estimatedBallCount = count;
            estimateLive = true;
        }
    }

    private void resetSamples() {
        filteredCurrent = Double.NaN;
        candidate = -1;
        estimateLive = false;
    }

    public void resetPossessionEstimate() {
        if (frontPower != 0 || backPower != 0) {
            return;
        }
        estimatedBallCount = 0;
        resetSamples();
    }

    public void updateLight() {
        int color = estimatedBallCount;
        if (color == 3 && (System.nanoTime() / 250_000_000L) % 2 != 0) {
            color = 0;
        }
        if (color == lastLightColor) {
            return;
        }
        switch (color) {
            case 1:
                ballLight.orange();
                break;
            case 2:
                ballLight.yellow();
                break;
            case 3:
            case 4:
                ballLight.green();
                break;
            default:
                ballLight.off();
        }
        lastLightColor = color;
    }

    public int getBallCount() {
        return estimatedBallCount;
    }
    public boolean isEstimateLive() {
        return estimateLive;
    }
    public double getFilteredCurrent() {
        return filteredCurrent;
    }
    public Side getConfiguredSide() {
        if (waitingForRails) {
            return null;
        } else {
            return route;
        }
    }
    public Pivot getPivot() {
        return pivot;
    }
    public double getRampPosition() {
        return flowerRamp.getPosition();
    }

    private static long elapsedMs(long start) {
        return (System.nanoTime() - start) / 1_000_000L;
    }
}