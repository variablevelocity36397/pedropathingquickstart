package org.firstinspires.ftc.teamcode.vision;

import android.util.Size;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.WhiteBalanceControl;
import org.firstinspires.ftc.vision.VisionPortal;

/**
 * TeleOp OpMode that uses the webcam and BallDetectionProcessor to find a colored ball
 * and automatically steer and drive toward it using a mecanum drivetrain.
 *
 * Think of the robot like a dog chasing a tennis ball, using 3 simple modes (states):
 *   - TRACKING: Finds the ball then turns to center it in the camera and drive toward it.
 *   - HOLD: Just lost sight of the ball for a split second (maybe a glare or blink), so it pauses briefly.
 *   - SEARCH: Hasn't seen the ball for a while, so it stops moving forward (and can optionally spin to look).
 *
 * Smart driving tricks built into this program:
 *   - "Turn first, then drive": If the ball is way off to the side, forward speed slows down
 *     so the robot lines up first instead of driving past it.
 *   - Minimum push (MIN_POWER): Like pushing a heavy cardboard box on carpet, motors need a
 *     small minimum shove to overcome friction before the wheels even start turning.
 *   - Angled camera support (CAMERA_YAW_DEG): Because the camera is mounted at a 45-degree angle,
 *     the robot mixes forward and sideways strafe power so it drives straight along the camera's view.
 */
@TeleOp(name = "Ball Tracker and Chase", group = "Vision")
public class BallChasingProgram extends LinearOpMode {

    // =========================================================
    // TUNING CONSTANTS (For 320x240 effective resolution)
    // =========================================================
    /** Turning strength (Proportional gain): higher = spins faster when the ball is left or right of center. */
    public static double KP_TURN = 0.002;
    /** Forward driving strength (Proportional gain): higher = drives faster when the ball looks far away. */
    public static double KP_FORWARD = 0.0025;
    /** Left/right "close enough" zone in pixels so the robot doesn't jitter when already lined up. */
    public static double DEADBAND_X = 25.0;
    /** Up/down "close enough" zone in pixels so the robot stops smoothly once it reaches the ball. */
    public static double DEADBAND_Y = 25.0;

    // Static friction feedforward & max speed limits
    /** Minimum motor power (10%) needed to overcome wheel friction so the robot actually starts moving. */
    public static double MIN_POWER = 0.10;
    /** Maximum motor power cap (30% speed limit) so the robot chases smoothly without crashing. */
    public static double MAX_POWER = 0.30;

    // Lost-target behavior
    /** How many milliseconds to briefly pause in HOLD mode after losing sight of the ball. */
    public static double HOLD_LAST_MS = 100;     // brief dropout bridge (coasting/overshoot risk if long)
    /** Maximum age (in milliseconds) of a camera frame before we treat it as frozen/old data. */
    public static double STALE_FRAME_MS = 250;   // ignore detections older than this (camera froze)
    /** Spin power used while in SEARCH mode (0.0 means stay still; e.g. 0.2 means slowly spin to look). */
    public static double SEARCH_TURN_POWER = 0.0; // set e.g. 0.2 to rotate and search when lost; 0 = stop

    // Camera white balance: 0 = automatic. If the image has a color tint, try a manual
    // value such as 4500 (warm/indoor) to 6500 (daylight) until colors look natural.
    /**
     * Camera color temperature in Kelvin (0 = automatic).
     * Like adjusting a phone camera filter so yellow/orange gym lights don't make colors look weird.
     */
    public static double WB_TEMPERATURE_K = 0;

    // 320x240 resolution coordinates
    /** Width of the processed camera picture in pixels (320 px). */
    public static final double FRAME_WIDTH = BallDetectionProcessor.PROCESS_WIDTH;
    /** Horizontal middle pixel of the camera picture (160 px). */
    public static final double CAMERA_CENTER_X = FRAME_WIDTH / 2.0;
    /** Optional pixel shift left/right if the camera is not mounted directly in the center of the robot. */
    public static double CAMERA_X_OFFSET = 0.0;   // px; shift if camera is not centered on the robot
    /**
     * Target vertical pixel (Y) where the ball should sit when the robot is close enough to stop.
     * In camera images, Y=0 is the top and Y=240 is the bottom, so a closer ball appears near the bottom (~190).
     */
    public static double TARGET_Y = 190.0;        // Target near bottom of frame when ball is close

    // Camera is yawed relative to the robot's forward direction.
    // Positive = camera points to the RIGHT of robot forward, negative = LEFT. Flip sign if it drives the wrong way.
    /**
     * Angle (in degrees) that the camera is twisted compared to the robot's front.
     * Positive means angled right; negative means angled left.
     */
    public static double CAMERA_YAW_DEG = 45.0;

    /**
     * The three chasing modes the robot can be in:
     *   - TRACKING: Ball is visible; actively steering and driving toward it.
     *   - HOLD: Ball just disappeared for a tiny fraction of a second; pausing briefly.
     *   - SEARCH: Ball is lost; stopped driving forward (or spinning to search).
     */
    private enum State { TRACKING, HOLD, SEARCH }

    /** Custom OpenCV color/shape detector that finds the ball in each camera frame. */
    private BallDetectionProcessor ballDetectionProcessor;
    /** Video pipeline that connects "Webcam 1" to the ball detection processor. */
    private VisionPortal visionPortal;

    /**
     * Main OpMode lifecycle method (runs from INIT through PLAY until STOP).
     *
     * Step by step:
     *   1. Initializes the mecanum drivetrain, webcam, ball detector, and white balance.
     *   2. During INIT (before you press PLAY), shows live ball and HSV color numbers on
     *      the Driver Station so you can verify the camera sees the ball properly.
     *   3. While active, grabs the latest ball snapshot every loop, computes turn and approach
     *      speeds, converts the approach speed for the angled camera, drives the motors, and
     *      prints telemetry.
     *   4. When stopped, stops all motors and closes the camera cleanly.
     */
    @Override
    public void runOpMode() {
        MecanumDrive robotDrive = new MecanumDrive();
        robotDrive.init(hardwareMap);

        ballDetectionProcessor = new BallDetectionProcessor();

        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .setCameraResolution(new Size(320, 240))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .addProcessor(ballDetectionProcessor)
                .build();

        // Camera color fix: the webcam's own white balance can drift (e.g. a red tint).
        // Must be applied once the camera is streaming.
        configureCameraColor();

        // Live detection preview during init so HSV / circularity can be tuned before Start
        while (opModeInInit()) {
            BallDetectionProcessor.BallPosition ball = ballDetectionProcessor.getBallPosition();
            telemetry.addData("Status", "Initialized at 320x240. Waiting for Start.");
            addBallTelemetry(ball);
            telemetry.addData("Camera FPS", "%.1f", visionPortal.getFps());
            telemetry.update();
            sleep(50);
        }

        State state = State.SEARCH;
        ElapsedTime lostTimer = new ElapsedTime();
        double lastForward = 0.0;
        double lastRotate = 0.0;

        while (opModeIsActive()) {

            // 1. GET ATOMIC SNAPSHOT FROM THE PROCESSOR
            BallDetectionProcessor.BallPosition ball = ballDetectionProcessor.getBallPosition();
            boolean fresh = ball.ageMs() < STALE_FRAME_MS;
            boolean valid = ball.detected && fresh;

            double forwardPower;
            double rotatePower;
            double strafePower = 0.0;

            if (valid) {
                state = State.TRACKING;
                lostTimer.reset();

                // 2. CALCULATE ERROR
                double errorX = ball.x - (CAMERA_CENTER_X + CAMERA_X_OFFSET);
                double errorY = TARGET_Y - ball.y;

                // 3. P CONTROL + STATIC FEEDFORWARD (P term starts at 0 at the deadband edge)
                rotatePower = control(errorX, DEADBAND_X, KP_TURN, MIN_POWER, MAX_POWER);
                forwardPower = control(errorY, DEADBAND_Y, KP_FORWARD, MIN_POWER, MAX_POWER);

                // 4. TURN FIRST, THEN COMMIT: scale forward down when badly misaligned
                double alignment = Math.max(0.0, 1.0 - Math.abs(errorX) / CAMERA_CENTER_X);
                forwardPower *= alignment;

                // 5. CAMERA IS YAWED: the ball is kept centered in the camera, so the ball lies along
                // the camera axis. Split the approach speed into robot forward + strafe components.
                double yaw = Math.toRadians(CAMERA_YAW_DEG);
                double approach = forwardPower;
                forwardPower = approach * Math.cos(yaw);
                strafePower = approach * Math.sin(yaw);

                lastForward = forwardPower;
                lastRotate = rotatePower;

                telemetry.addData("Error X", "%.1f", errorX);
                telemetry.addData("Error Y", "%.1f", errorY);
            } else if (state != State.SEARCH && lostTimer.milliseconds() < HOLD_LAST_MS) {
                // Brief dropout: keep the last command to avoid stutter
                state = State.HOLD;
                forwardPower = 0.0; // do not keep driving blind: latency causes overshoot
                rotatePower = 0.0;
            } else {
                // Lost: stop driving forward, optionally rotate to search
                state = State.SEARCH;
                forwardPower = 0.0;
                rotatePower = SEARCH_TURN_POWER;
                lastForward = 0.0;
                lastRotate = 0.0;
            }

            // 5. APPLY POWER TO DRIVETRAIN
            robotDrive.drive(forwardPower, strafePower, rotatePower);

            telemetry.addData("State", state);
            if (!fresh) telemetry.addData("WARNING", "Stale camera data (%.0f ms)", ball.ageMs());
            addBallTelemetry(ball);
            telemetry.addData("Motor Power - Forward", "%.2f", forwardPower);
            telemetry.addData("Motor Power - Turn", "%.2f", rotatePower);
            telemetry.addData("Camera FPS", "%.1f", visionPortal.getFps());
            telemetry.update();
        }
        robotDrive.drive(0.0, 0.0, 0.0);
        visionPortal.close();
    }

    /**
     * Proportional control with a deadband and static-friction feedforward.
     * Outside the deadband, output = kS + kP*(|error| - deadband), so the P term starts at 0
     * and only the kS (MIN_POWER) step remains at the deadband edge.
     *
     * In plain English:
     *   - If the error is inside the "close enough" deadband, return 0 (stop moving).
     *   - Otherwise, start with a small boost (kS) to overcome friction, add extra speed
     *     depending on how far off you are (kP), cap it at the speed limit (max), and keep
     *     the same +/- direction as the error.
     *
     * @param error    how far away we are from the target (in pixels).
     * @param deadband the "close enough" zone where output becomes 0.
     * @param kP       how strongly speed grows with error.
     * @param kS       minimum power boost to overcome wheel friction.
     * @param max      maximum allowed speed (speed limit).
     * @return motor power between -max and +max.
     */
    static double control(double error, double deadband, double kP, double kS, double max) {
        double absErr = Math.abs(error);
        if (absErr <= deadband) return 0.0;
        double magnitude = kP * (absErr - deadband) + kS;
        return Math.copySign(Math.min(magnitude, max), error);
    }

    /**
     * Waits up to 4 seconds for the webcam to start streaming, then sets its white balance
     * (either AUTO or a fixed Kelvin temperature) so colors stay consistent under gym lights.
     */
    private void configureCameraColor() {
        ElapsedTime wait = new ElapsedTime();
        while (!isStopRequested()
                && visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING
                && wait.seconds() < 4.0) {
            sleep(20);
        }
        if (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            telemetry.addData("Camera", "Not streaming; skipped color setup");
            return;
        }
        try {
            WhiteBalanceControl wb = visionPortal.getCameraControl(WhiteBalanceControl.class);
            if (wb == null) {
                telemetry.addData("White balance", "control not available");
            } else if (WB_TEMPERATURE_K <= 0) {
                wb.setMode(WhiteBalanceControl.Mode.AUTO);
                telemetry.addData("White balance", "AUTO");
            } else {
                int k = (int) Range.clip(WB_TEMPERATURE_K,
                        wb.getMinWhiteBalanceTemperature(), wb.getMaxWhiteBalanceTemperature());
                wb.setMode(WhiteBalanceControl.Mode.MANUAL);
                wb.setWhiteBalanceTemperature(k);
                telemetry.addData("White balance", "MANUAL %d K", k);
            }
        } catch (Exception e) {
            telemetry.addData("White balance", "setup failed: " + e.getMessage());
        }
    }

    /**
     * Sends helpful ball-tracking and color-tuning diagnostics to the Driver Station screen.
     * Tip: Aim the center crosshair at your ball during INIT and read "Center HSV" to find
     * the best color bounds for BallDetectionProcessor.
     *
     * @param ball the latest BallPosition snapshot from BallDetectionProcessor.
     */
    private void addBallTelemetry(BallDetectionProcessor.BallPosition ball) {
        if (ball.detected) {
            telemetry.addData("Ball", "x=%.1f  y=%.1f  r=%.1f  area=%.0f",
                    ball.x, ball.y, ball.radius, ball.area);
        } else {
            telemetry.addData("Ball", "Not Detected");
        }
        telemetry.addData("Center HSV", fmtHsv(ballDetectionProcessor.getCenterHsv()));
        double[] raw = ballDetectionProcessor.getCenterRaw();
        telemetry.addData("Center raw (" + ballDetectionProcessor.getChannels() + " ch)",
                raw == null ? "n/a" : java.util.Arrays.toString(raw));
        telemetry.addData("Detected-blob HSV", fmtHsv(ballDetectionProcessor.getBlobHsv()));
    }

    /**
     * Formats an HSV color array into an easy-to-read label like "H=25 S=180 V=210".
     *
     * @param hsv a 3-element array containing Hue, Saturation, and Value (or null).
     * @return formatted text for telemetry, or "n/a" if unavailable.
     */
    private static String fmtHsv(double[] hsv) {
        if (hsv == null || hsv.length < 3) return "n/a";
        return String.format("H=%.0f S=%.0f V=%.0f", hsv[0], hsv[1], hsv[2]);
    }
}
