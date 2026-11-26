package org.firstinspires.ftc.teamcode.vision;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import java.util.List;


/**
 * Autonomous OpMode that automatically rotates the robot to face your alliance's AprilTag
 * using preset PD tuning values (no gamepad controller needed).
 *
 * This works just like AutoAlign, except it runs in Autonomous mode without live D-pad tuning.
 *
 * How the turning works (PD Controller):
 * Think of turning your head to look straight at a friend:
 *   - P (Proportional): The farther off-target you are, the faster you turn.
 *     As you get closer to facing the tag, you slow down.
 *   - D (Derivative): Acts like brakes. If the robot is spinning quickly toward the tag,
 *     D slows it down early so it stops smoothly instead of wobbling back and forth.
 *
 * Safety & filtering built in:
 *   - Waits 1 second after pressing PLAY before spinning so the camera can settle.
 *   - Only looks at your alliance's AprilTag IDs (Red or Blue).
 *   - Only aligns to upright tags (roll angle within +/- 90 degrees).
 *   - Caps spinning speed at 40% power (-0.4 to 0.4) so the robot stays under control.
 */
@Autonomous
public class AutoAlignWithoutController extends OpMode {

    /** The robot's "eyes" - manages the webcam and detects AprilTags. */
    private final AprilTagDetection aprilTagDetection = new AprilTagDetection();
    /** The robot's "wheels" - controls the four mecanum drive motors. */
    private final MecanumDrive drive = new MecanumDrive();

    //----------------------PD Variables--------------------------//

    /**
     * Proportional gain (turning strength).
     * Higher kP makes the robot turn faster toward the tag, but too high will make it overshoot and wiggle.
     */
    double kP = 0.005;
    /**
     * How many degrees off-center the robot currently is from the tag.
     * 0 means aimed dead center; positive or negative tells which way to spin.
     */
    double error = 0;
    /**
     * The error measured during the previous loop.
     * Saved so we can tell how fast the error is shrinking (needed for the D "brakes").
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
    double kD = 0.002;
    /** Current stopwatch time in seconds (from the OpMode runtime). */
    double curTime = 0;
    /** Previous loop's stopwatch time in seconds, used to calculate elapsed time (dT). */
    double lastTime = 0;

    //------------------Driving Setup----------------------//

    /** Mecanum movement powers: forward/back, sideways strafe, and spinning in place (rotate). */
    double forward, strafe, rotate;

    //----------------Controller based PID tuning----------------//

    /** Leftover step-size presets from the controller-tuned version (unused in Autonomous). */
    double[] stepSizes = {1.0, 0.1, 0.001, 0.0001};
    /** Active index into stepSizes (unused in Autonomous). */
    int stepIndex = 2;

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
     * Main autonomous loop that runs over and over (like a heartbeat) while the OpMode is active.
     *
     * Each pass through the loop does 4 things:
     *   1. Asks the webcam for any AprilTags currently in view.
     *   2. After the 1-second warm-up, finds the first tag that matches our alliance,
     *      has valid 3D position data, and is upright (roll angle less than 90 degrees).
     *   3. Calculates spin power using the PD formula (capped between -0.4 and 0.4).
     *   4. Sends the power to the wheels and prints live stats on the Driver Station screen.
     */
    @Override
    public void loop() {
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
                    boolean foundValidTag = true;
                    //added camera fps
                    telemetry.addData("Camera FPS", aprilTagDetection.getCameraFps());

                    // adding for offset
                    telemetry.addData("X offset (Left/Right)", detection.ftcPose.x);
                    telemetry.addData("Y offset (Forward/Back)", detection.ftcPose.y);
                    telemetry.addData("Z Offset", detection.ftcPose.z);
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
        telemetry.addData("Tuning P", kP);
        telemetry.addData("Tuning D", kD);
    }
}
