package org.firstinspires.ftc.teamcode.vision;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import java.util.List;

/**
 * TeleOp OpMode that uses the robot's webcam to spot your team's AprilTags
 * (special QR-code-like markers on the field) and automatically spins the robot
 * in place until it is facing straight at the tag.
 *
 * How the turning works (PD Controller):
 * Think of turning your head to look straight at a friend:
 *   - P (Proportional): The farther away you are looking, the faster you turn.
 *     As you get closer to facing them, you slow down.
 *   - D (Derivative): Acts like brakes. If you are spinning really fast toward
 *     the target, D slows you down early so you don't spin past it and wobble.
 *
 * Safety & filtering built in:
 *   - Waits 1 second after pressing PLAY before spinning so the camera can settle.
 *   - Only looks at your alliance's AprilTag IDs (Red or Blue).
 *   - Only aligns to upright tags (roll angle within +/- 90 degrees).
 *   - Caps spinning speed at 40% power (-0.4 to 0.4) so the robot stays under control.
 *
 * Gamepad 1 live tuning controls (lets you adjust PD values without re-uploading code):
 *   - B button: Switch how big each button press adjustment is (step size).
 *   - D-pad Right / Left: Increase / decrease kP (turning strength).
 *   - D-pad Up / Down: Increase / decrease kD (braking strength).
 */
@TeleOp
public class AutoAlign extends OpMode {

    /** The robot's "eyes" - manages the webcam and detects AprilTags. */
    private final AprilTagDetection aprilTagDetection = new AprilTagDetection();
    /** The robot's "wheels" - controls the four mecanum drive motors. */
    private final MecanumDrive drive = new MecanumDrive();

    //----------------------PD Variables--------------------------//

    /**
     * Proportional gain (turning strength).
     * Higher kP makes the robot turn faster toward the tag, but too high will make it overshoot and wiggle.
     */
    double kP = 0.015;
    /**
     * How many degrees off-center the robot currently is from the tag.
     * 0 means aimed dead center; positive or negative tells which way to spin.
     */
    double error = 0;
    /**
     * The error measured during the previous loop.
     * Saved so we can see how fast the error is shrinking (needed for the D "brakes").
     */
    double lastError = 0;
    /**
     * Target angle in degrees where we want the tag to line up.
     * 0 means straight ahead of the camera; adjust this if the camera is mounted off-center.
     */
    double goalX = 0; // offset here//
    /**
     * The "close enough" zone (deadband) in degrees.
     * If the robot is within +/- 1 degree of the target, it stops spinning so it doesn't jitter.
     */
    double angleTolerance = 1;
    /**
     * Derivative gain (braking strength).
     * Pushes back against fast spinning to help the robot stop smoothly without overshooting.
     */
    double kD = 0.0;
    /** Current stopwatch time in seconds (from the OpMode runtime). */
    double curTime = 0;
    /** Previous loop's stopwatch time in seconds, used to calculate elapsed time (dT). */
    double lastTime = 0;

    //------------------Driving Setup----------------------//

    /** Mecanum movement powers: forward/back, sideways strafe, and spinning in place (rotate). */
    double forward, strafe, rotate;

    //----------------Controller based PID tuning----------------//

    /**
     * Different "click sizes" for live tuning with the D-pad,
     * from big jumps (1.0) down to tiny fine-tuning nudges (0.0001).
     */
    double[] stepSizes = {1.0, 0.1, 0.001, 0.0001};
    /** Keeps track of which step size in stepSizes is currently selected (starts at 0.001). */
    int stepIndex = 2;
    /**
     * Remembers whether each tuning button (B and D-pad directions) was already pressed last loop.
     * Because loop() runs dozens of times per second, this makes sure one button tap only changes
     * a value ONCE instead of changing it 50 times while your finger is still on the button.
     */
    boolean lastB, lastU, lastD, lastL, lastR; // Compact state trackers

    /** List of AprilTag ID numbers that belong to the Red alliance. */
    public List<Integer> red = List.of(
            30, 31, 32, 33, 34, 35, 36, 37
    );

    /** List of AprilTag ID numbers that belong to the Blue alliance. */
    public List<Integer> blue = List.of(
            38, 39, 40, 41, 42, 43, 44, 45
    );

    /** Team switch: set to true when playing on the Blue alliance, or false for the Red alliance. */
    public static boolean IS_TEAM_BLUE = false;

    /**
     * Picks the right list of AprilTag IDs for whichever alliance we are playing on.
     *
     * @return the blue tag ID list if IS_TEAM_BLUE is true, otherwise the red tag ID list.
     */
    public List<Integer> getMyTeamIds() {
        return IS_TEAM_BLUE ? blue : red;
    }

    /** Stopwatch used to wait 1 second after pressing PLAY before auto-align starts turning. */
    ElapsedTime timer = new ElapsedTime();

    /**
     * Runs once when you tap INIT on the Driver Station.
     * Turns on the webcam/AprilTag detector and connects to the mecanum drive motors.
     */
    @Override
    public void init() {
        aprilTagDetection.initAprilTag(hardwareMap); // Passes hardwareMap explicitly
        drive.init(hardwareMap);
        telemetry.addLine("Initialized and starting runOpMode");
    }

    /**
     * Runs once when you tap PLAY on the Driver Station.
     * Resets all stopwatches to zero so time-based math starts fresh.
     */
    public void start() {
        resetRuntime();
        curTime = getRuntime();
        lastTime = getRuntime();
        timer.reset();
    }

    /**
     * Main loop that runs over and over (like a heartbeat) while the OpMode is active.
     *
     * Each pass through the loop does 5 things:
     *   1. Checks gamepad1 buttons so you can tweak kP, kD, and step size on the fly.
     *   2. Asks the webcam for any AprilTags currently in view.
     *   3. After the 1-second warm-up, finds the first tag that matches our alliance,
     *      has valid 3D position data, and is upright (roll angle less than 90 degrees).
     *   4. Calculates spin power using the PD formula (capped between -0.4 and 0.4).
     *   5. Sends the power to the wheels and prints live stats on the Driver Station screen.
     */
    @Override
    public void loop() {
        // --- COMPACT LIVE TUNING CONTROLS ---
        if (gamepad1.b && !lastB) stepIndex = (stepIndex + 1) % 4;
        lastB = gamepad1.b;

        if (gamepad1.dpad_right && !lastR) kP += stepSizes[stepIndex];
        if (gamepad1.dpad_left && !lastL) kP = Math.max(0, kP - stepSizes[stepIndex]);
        lastR = gamepad1.dpad_right; lastL = gamepad1.dpad_left;

        if (gamepad1.dpad_up && !lastU) kD += stepSizes[stepIndex];
        if (gamepad1.dpad_down && !lastD) kD = Math.max(0, kD - stepSizes[stepIndex]);
        lastU = gamepad1.dpad_up; lastD = gamepad1.dpad_down;

        //=---------Get Mecanum Drive inputs=----------//
        forward = 0.0;
        strafe = 0.0;
        rotate = 0.0;

        //---------- Get apriltag info------------//

        List<org.firstinspires.ftc.vision.apriltag.AprilTagDetection> detections = aprilTagDetection.getDetections();

        if (timer.seconds() > 1.0) {

            if (detections != null && !detections.isEmpty()) {
                List<Integer> myTeamIds = this.getMyTeamIds();
                for (org.firstinspires.ftc.vision.apriltag.AprilTagDetection detection : detections) {
                    if (!myTeamIds.contains((Integer) detection.id)) {
                        telemetry.addData("skipping April tag", detection.id);
                        continue;
                    }
                    // ADD THIS SAFETY CHECK: Skip if the 3D position hasn't calculated yet
                    if (detection.ftcPose == null) {
                        continue;
                    }

                    double roll = detection.ftcPose.roll;
                    boolean isCellUp = Math.abs(roll) < 90.0;

                    telemetry.addData("Detected Tag ID", detection.id);
                    telemetry.addData("Roll Angle", "%.1f deg", roll);
                    telemetry.addData("CELL State", isCellUp);

                    if (!isCellUp) {
                        continue;
                    }

                    //added camera fps
                    telemetry.addData("Camera FPS", aprilTagDetection.getCameraFps());

                    // adding for offset
                    telemetry.addData("X offset (Left/Right)", detection.ftcPose.x);
                    telemetry.addData("Y offset (Forward/Back)", detection.ftcPose.y);
                    telemetry.addData("Z Offset (Up/Down)", detection.ftcPose.z);
                    //end of offset

                    telemetry.addData("detected April tag", detection.id);
                    error = goalX - detection.ftcPose.bearing;
                    if (Math.abs(error) < angleTolerance) {
                        rotate = 0;
                    } else {
                        double pTerm = error * kP;

                        curTime = getRuntime();
                        double dT = curTime - lastTime;
                        if (dT <= 0) dT = 0.001;
                        double dTerm = ((error - lastError) / dT) * kD;

                        rotate = Range.clip(pTerm + dTerm, -0.4, 0.4);

                        lastError = error;
                        lastTime = curTime;
                    }
                    telemetry.addData("parameters updated to ", rotate);
                    break;

                }
            } else {
                lastTime = getRuntime();
                lastError = 0;
                //TODO : inspect the else condition
                rotate = 0.0;
            }

        } else {
            lastError = 0;
            lastTime = getRuntime();
        }

        //drive motors//
        drive.drive(forward, strafe, rotate);

        //-----telemetry------//

        if (detections != null) {
            if (timer.seconds() > 1) {
                telemetry.addLine("AUTO ALIGN");
            }
            telemetry.addData("ERROR", error);
        } else {
            telemetry.addLine("MANUAL Rotate Mode");
        }
        telemetry.addLine("--------------------");
        // Added the variables so they actually display
        telemetry.addData("Tuning P", "%.4f (D-PAD L/R) kP", kP);
        telemetry.addData("Tuning D", "%.4f (D-PAD U/D) kD", kD);
        telemetry.addData("Step Size", "%.4f (B Button)", stepSizes[stepIndex]);

    }
}
