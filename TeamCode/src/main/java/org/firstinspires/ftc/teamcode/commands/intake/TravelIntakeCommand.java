package org.firstinspires.ftc.teamcode.commands.intake;

import com.qualcomm.robotcore.hardware.Gamepad;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystems.Intake;

public class TravelIntakeCommand extends CommandBase {
    private final Robot robot;
    private final Intake intake;
    private final Gamepad driver;
    private final Gamepad operator;
    private static final double VELOCITY_DEADZONE = 3.0;
    private boolean previousB;
    private boolean previousX;
    private boolean previousY;
    private boolean previousLB;
    private boolean previousRB;

    public TravelIntakeCommand(Robot robot, Gamepad driver, Gamepad operator) {
        this.robot = robot;
        this.intake = robot.intake;
        this.driver = driver;
        this.operator = operator;

        addRequirements(intake);
    }
    public double getForwardSpeed() {
        if (!robot.poseReady()) {
            return Double.NaN;
        }

        double heading = robot.pinpoint.getPosition().getHeading(AngleUnit.RADIANS);
        double vx = robot.pinpoint.getVelX(DistanceUnit.INCH);
        double vy = robot.pinpoint.getVelY(DistanceUnit.INCH);
        // dot product equation
        return vx * Math.cos(heading) + vy * Math.sin(heading);
    }
    private void rememberButtons() {
        previousB = driver.b;
        previousX = driver.x;
        previousY = driver.y;

        previousLB = operator.left_bumper;
        previousRB = operator.right_bumper;
    }

    @Override
    public void initialize() {
        rememberButtons();
    }
    /*
    - RT takes priority over LT
    - Driver 2's rail selection takes priority over Driver 1 when pressed simultaneously
    - Velocity never automatically changes  rail configuration
    - Moving forward doesn't automatically retract the pivot
    - The receiving position takes priority while reversing or intaking backward.
     */
    @Override
    public void execute() {
        double forwardSpeed = getForwardSpeed();
        if (driver.b && !previousB) {
            intake.cyclePivot();
        }
        if (driver.right_trigger > 0.5) {
            intake.receive();
            intake.setMotors(-Intake.REVERSE_POWER, -Intake.REVERSE_POWER);
        } else if (driver.left_trigger > 0.5
                && Double.isFinite(forwardSpeed)) {
            if (forwardSpeed > VELOCITY_DEADZONE) {
                intake.setMotors(Intake.INTAKE_POWER, 0);
            } else if (forwardSpeed < -VELOCITY_DEADZONE) {
                intake.receive();
                intake.setMotors(0, Intake.INTAKE_POWER);
            } else {
                intake.intakeBoth();
            }
        } else {
            intake.stop();
        }
        if (operator.left_bumper && !previousLB) {
            intake.setBackRails();
        } else if (operator.right_bumper && !previousRB) {
            intake.setFrontRails();
        } else if (driver.x && !previousX) {
            intake.cycleRails();
        }
        if (driver.y && !previousY) {
            intake.resetPossessionEstimate();
        }
        if (driver.dpad_up) {
            intake.rampUp();

        } else if (driver.dpad_down) {
            intake.rampDown();
        }
        rememberButtons();
    }
    @Override
    public void end(boolean interrupted) {
        intake.stop();
    }
}