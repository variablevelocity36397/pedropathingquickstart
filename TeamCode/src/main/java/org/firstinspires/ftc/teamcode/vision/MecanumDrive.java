package org.firstinspires.ftc.teamcode.vision;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * Controls a four-wheel mecanum drivetrain and the Control Hub's built-in IMU (gyro/compass).
 *
 * What makes mecanum wheels special?
 * Each wheel has angled rollers around the rim. By spinning the 4 wheels with its rollers
 * in specific combinations, the robot can drive forward/backward, slide straight sideways ("strafe"),
 * spin in place, or do all three at the same time!
 *
 * Two ways to drive with this class:
 *   - drive(): Robot-relative driving. "Forward" always means whichever way the robot's front(intake) points.
 *   - driveFieldRelative(): Field-relative driving. Uses the IMU compass so "forward" always
 *     drives away from the driver, even if the robot has spun around backwards.
 */
public class MecanumDrive {

    /** The four individual motors moving the mecanum wheels. */
    private DcMotor frontLeftMotor, backLeftMotor, frontRightMotor, backRightMotor;
    /**
     * The Control Hub's built-in IMU (Inertial Measurement Unit).
     * Works like a digital compass so the robot always knows which angle it is facing.
     */
    private IMU imu;

    /**
     * Connects to the four drive motors and the IMU from the Robot Controller configuration.
     *
     * What gets configured here:
     *   - Reverses both left-side motors (since motors on opposite sides of a robot face opposite
     *     directions, reversing one side ensures positive power drives all wheels forward).
     *   - Enables RUN_USING_ENCODER mode, which allows us to control set the motor speed
     *     at a predictable rate.
     *   - Tells the IMU how the REV Control Hub is physically mounted on the robot.
     *
     * @param hwMap the robot's HardwareMap containing the motors and "imu".
     */
    public void init(HardwareMap hwMap) {
        frontLeftMotor = hwMap.get(DcMotor.class, "front_left_motor");
        backLeftMotor = hwMap.get(DcMotor.class, "back_left_motor");
        frontRightMotor = hwMap.get(DcMotor.class, "front_right_motor");
        backRightMotor = hwMap.get(DcMotor.class, "back_right_motor");

        // Set motor directions (Back left side reversed for normal driving)
        // (both left motors are reversed, matching the TeleOp / CheckDrivetrainDirection setup)
        frontLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        frontLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Initialize IMU
        imu = hwMap.get(IMU.class, "imu");

        RevHubOrientationOnRobot revOrientation = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP);

        IMU.Parameters parameters = new IMU.Parameters(revOrientation);
        imu.initialize(parameters);
    }

    /**
     * Drives the robot in robot-relative mode using standard mecanum wheel mixing math.
     *
     * Why do we divide by maxPower (normalization)?
     * Motors only accept powers from -1.0 to 1.0 (100%). If you ask for 1.0 forward AND
     * 1.0 rotate at the same time, one wheel would ask for 2.0 (200%)! Dividing all four wheels
     * by the largest requested number shrinks them proportionally so the robot still moves in
     * the exact direction you asked for instead of veering off course.
     *
     * @param forward forward/backward speed (-1.0 full reverse to +1.0 full forward).
     * @param strafe  moving sideways speed (-1.0 full left to +1.0 full right).
     * @param rotate  turning-in-place speed (-1.0 to +1.0).
     */
    public void drive(double forward, double strafe, double rotate) {
        double frontLeftPower = forward + strafe + rotate;
        double backLeftPower = forward - strafe + rotate;
        double frontRightPower = forward - strafe - rotate;
        double backRightPower = forward + strafe - rotate;

        double maxPower = 1.0;
        double maxSpeed = 1.0;

        maxPower = Math.max(maxPower, Math.abs(frontLeftPower));
        maxPower = Math.max(maxPower, Math.abs(backLeftPower));
        maxPower = Math.max(maxPower, Math.abs(frontRightPower));
        maxPower = Math.max(maxPower, Math.abs(backRightPower));

        // Corrected motor variable power assignments
        frontLeftMotor.setPower(maxSpeed * (frontLeftPower / maxPower));
        backLeftMotor.setPower(maxSpeed * (backLeftPower / maxPower));
        frontRightMotor.setPower(maxSpeed * (frontRightPower / maxPower));
        backRightMotor.setPower(maxSpeed * (backRightPower / maxPower));
    }

    /**
     * Drives the robot in field-relative mode using the IMU heading angle.
     *
     * Think of steering a character in a top-down video game: pushing the joystick "up" always
     * moves the robot away from you across the field, no matter which direction the robot is
     * currently facing. This method reads the robot's current compass angle (yaw) from the IMU
     * and rotates your forward/strafe command to match.
     *
     * @param forward desired speed away from / toward the driver (-1.0 to +1.0).
     * @param strafe  desired speed left / right across the field (-1.0 to +1.0).
     * @param rotate  turning-in-place speed (-1.0 to +1.0).
     */
    public void driveFieldRelative(double forward, double strafe, double rotate) {
        double theta = Math.atan2(forward, strafe);
        double r = Math.hypot(strafe, forward);

        theta = AngleUnit.normalizeRadians(theta -
                imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS));

        double newForward = r * Math.sin(theta);
        double newStrafe = r * Math.cos(theta);

        this.drive(newForward, newStrafe, rotate);
    }
}
