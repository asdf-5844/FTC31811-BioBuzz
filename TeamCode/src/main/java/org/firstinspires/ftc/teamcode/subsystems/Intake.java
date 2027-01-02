package org.firstinspires.ftc.teamcode.subsystems;

import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

public class Intake extends SubsystemBase {
    public enum Side { FRONT, SWITCHING, BACK }
    public enum Pivot { UP, RECEIVING, DOWN }

    // Tuned very precisely
    public static double FRONT_RAIL_OPEN = 0.125, FRONT_RAIL_ENGAGED = 0.215;
    public static double BACK_RAIL_OPEN = 0.465, BACK_RAIL_ENGAGED = 0.535;
    public static double PIVOT_UP = 0.33, PIVOT_RECEIVING = 0.72, PIVOT_DOWN = 0.79;
    public static double RAMP_UP = 0.07, RAMP_DOWN = 0.55;
    public static long RAIL_CLOSE_MS = 350;
    public static double INTAKE_POWER = 1.0, REVERSE_POWER = 0.6;
    public static double HOLD_POWER = 0.4;
    public static double FRONT_EMPTY_AMPS = 0.0;
    public static double BACK_EMPTY_AMPS = 0.0;
    private Side holdingSide;
    private double filteredFrontCurrent = Double.NaN;
    private double filteredBackCurrent = Double.NaN;

    private final DcMotorEx frontIntake, backIntake;
    private final Servo frontRails, backRails, intakePivot, flowerRamp;
    private final RGB ballLight;

    private Side route = Side.FRONT;
    private boolean waitingForRails;
    private long railsClosedAt;
    private Pivot pivot = Pivot.UP;
    private boolean movingDown = true;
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

    public void rampUp() {
        flowerRamp.setPosition(RAMP_UP);
    }

    public void rampDown() {
        flowerRamp.setPosition(RAMP_DOWN);
    }

    public void receive() {
        if (pivot != Pivot.RECEIVING) {
            cyclePivot();
        }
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

    public void setMotors(double front, double back) {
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

    public void setIntakeWithHold(double front, double back) {
        if (possession == Possession.FULL) {
            if (holdingSide == Side.FRONT && front == 0) {
                front = HOLD_POWER;
            }
            if (holdingSide == Side.BACK && back == 0) {
                back = HOLD_POWER;
            }
        }
        setMotors(front, back);
    }

    public Side getHoldingSide() {
        return holdingSide;
    }

    public void setFrontRails() {
        if (getConfiguredSide() == Side.BACK) {
            cycleRails();
        }
    }

    public void setBackRails() {
        if (getConfiguredSide() == Side.FRONT) {
            cycleRails();
        }
    }

    public void cycleRails() {
        if (waitingForRails) {
            return;
        }

        if (route == Side.FRONT) {
            frontRails.setPosition(FRONT_RAIL_ENGAGED);
            route = Side.BACK;
        } else {
            backRails.setPosition(BACK_RAIL_ENGAGED);
            route = Side.FRONT;
        }

        railsClosedAt = System.nanoTime();
        waitingForRails = true;
        resetSamples();
    }

    // SolversLib calls this once per scheduler loop. No sleep or motor pause.
    @Override
    public void periodic() {
        if (waitingForRails && elapsedMs(railsClosedAt) >= RAIL_CLOSE_MS) {
            if (route == Side.FRONT) {
                frontRails.setPosition(FRONT_RAIL_OPEN);
            } else {
                backRails.setPosition(BACK_RAIL_OPEN);
            }
            waitingForRails = false;
        }

        updatePossessionEstimate();
        updateLight();
    }

    // Current is only an estimate for the light
    // Tune thresholds
    public static double POLLEN_AMPS = 2.0;
    public static double FULL_AMPS = 7.0;
    public static double CURRENT_FILTER_ALPHA = 0.15;
    public static long CURRENT_STARTUP_MS = 300;
    public static long COUNT_STABLE_MS = 250;
    private enum Possession {
        EMPTY, PARTIAL, FULL
    }
    private Possession possession = Possession.EMPTY;
    private Possession candidate;
    private Possession lastLightState;
    private long motorStartedAt;
    private long candidateSince;
    private double filteredCurrent = Double.NaN;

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
        if (frontPower != INTAKE_POWER || backPower != INTAKE_POWER) {
            return;
        }

        if (waitingForRails || elapsedMs(motorStartedAt) < CURRENT_STARTUP_MS) {
            return;
        }

        double frontAmps = getFrontCurrent();
        double backAmps = getBackCurrent();

        if (!Double.isFinite(frontAmps) || !Double.isFinite(backAmps)
                || frontAmps < 0 || backAmps < 0) {
            resetSamples();
            return;
        }

        if (Double.isNaN(filteredFrontCurrent)) {
            filteredFrontCurrent = frontAmps;
            filteredBackCurrent = backAmps;
        } else {
            // filtering equations
            filteredFrontCurrent += CURRENT_FILTER_ALPHA * (frontAmps - filteredFrontCurrent);
            filteredBackCurrent += CURRENT_FILTER_ALPHA * (backAmps - filteredBackCurrent);
        }

        filteredCurrent = filteredFrontCurrent + filteredBackCurrent;
        Possession detected;

        if (filteredCurrent >= FULL_AMPS) {
            detected = Possession.FULL;
        } else if (filteredCurrent >= POLLEN_AMPS) {
            detected = Possession.PARTIAL;
        } else {
            detected = Possession.EMPTY;
        }

        if (detected != candidate) {
            candidate = detected;
            candidateSince = System.nanoTime();

        } else if (elapsedMs(candidateSince) >= COUNT_STABLE_MS) {

            if (candidate == Possession.FULL && possession != Possession.FULL) {
                double frontLoad = filteredFrontCurrent - FRONT_EMPTY_AMPS;
                double backLoad = filteredBackCurrent - BACK_EMPTY_AMPS;

                if (frontLoad >= backLoad) {
                    holdingSide = Side.FRONT;
                } else {
                    holdingSide = Side.BACK;
                }
            }

            if (candidate != Possession.FULL) {
                holdingSide = null;
            }
            possession = candidate;
        }
    }

    private void resetSamples() {
        filteredCurrent = Double.NaN;
        filteredFrontCurrent = Double.NaN;
        filteredBackCurrent = Double.NaN;
        candidate = null;
    }
    public void resetPossessionEstimate() {
        possession = Possession.EMPTY;
        holdingSide = null;
        resetSamples();
    }

    public void updateLight() {
        if (possession == lastLightState) {
            return;
        }

        switch (possession) {
            case EMPTY:
                ballLight.off();
                break;

            case PARTIAL:
                ballLight.orange();
                break;

            case FULL:
                ballLight.green();
                break;
        }

        lastLightState = possession;
    }

    public String getPossession() {
        return possession.name();
    }

    public double getFilteredCurrent() {
        return filteredCurrent;
    }
    public Side getConfiguredSide() {
        if (waitingForRails) {
            return Side.SWITCHING;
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