package org.firstinspires.ftc.teamcode.vision;

import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;

import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.Core;
import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.MatOfPoint;
import org.opencv.core.MatOfPoint2f;
import org.opencv.core.Point;
import org.opencv.core.Scalar;
import org.opencv.core.Size;
import org.opencv.imgproc.Imgproc;
import org.opencv.imgproc.Moments;

import java.util.ArrayList;
import java.util.List;

/**
 * Custom OpenCV VisionProcessor that scans every live webcam frame to find the biggest
 * round ball of a target color and reports its screen coordinates.
 *
 * How it spots the ball (like a chain of smart photo filters):
 *   1. Resizes the picture to 320x240 so the robot's processor can analyze it super fast.
 *   2. Softly blurs the image to smooth out grainy camera noise, then converts colors to HSV.
 *      Why HSV instead of RGB?
 *        - H (Hue) = the actual color on the rainbow wheel (e.g., yellow is around 20-30).
 *        - S (Saturation) = how bold/vivid the color is (low S looks washed-out or gray).
 *        - V (Value) = how bright or dark it is.
 *      Separating brightness from color helps the robot still recognize the ball in shadows!
 *   3. Creates a black-and-white "mask" where matching pixels turn white and everything else is black.
 *   4. Cleans up tiny stray white speckles and fills shiny glare holes on the ball.
 *   5. Traces outlines ("contours") around every white blob and picks the largest blob that
 *      passes our size and roundness (circularity) tests, ignoring tape or flat rectangles.
 *   6. Publishes a frozen BallPosition snapshot so the driving OpMode can read it safely
 *      from another thread without ever seeing half-updated numbers.
 */
public class BallDetectionProcessor implements VisionProcessor {

    // =========================================================
    // TUNING CONSTANTS
    // =========================================================
    // Adjust these HSV values to match your ball's color (OpenCV H is 0-180)
    /** Lowest Hue (0-180), Saturation (0-255), and Value (0-255) that still count as our ball's color. */
    public static double H_LOW = 20, S_LOW = 100, V_LOW = 100;   // Example: Yellow
    /** Highest Hue (0-180), Saturation (0-255), and Value (0-255) that still count as our ball's color. */
    public static double H_HIGH = 30, S_HIGH = 255, V_HIGH = 255;

    /** Minimum contour area (px, in 320x240 space) to be considered a ball. Tiny specks smaller than this are ignored. */
    public static double MIN_AREA = 150;
    /**
     * 4*pi*A/P^2 : 1.0 = perfect circle. Rejects tape, edges, rectangles.
     * Any blob less round than 0.6 is thrown out so only ball-shaped objects pass.
     */
    public static double MIN_CIRCULARITY = 0.6;

    /** Standard width (in pixels) used for image processing so tuning constants stay consistent. */
    public static final int PROCESS_WIDTH = 320;
    /** Standard height (in pixels) used for image processing so tuning constants stay consistent. */
    public static final int PROCESS_HEIGHT = 240;

    // Immutable snapshot class to prevent thread-safety race conditions (torn reads)
    /**
     * A frozen "snapshot" of where the ball was seen in one camera frame.
     *
     * Because the camera runs in the background while your OpMode drives the motors at the
     * same time, packaging all the numbers into one unchangeable (final) object makes sure
     * the robot never accidentally mixes an old X coordinate with a new Y coordinate.
     */
    public static class BallPosition {
        /** Default empty snapshot used before any camera frame has been processed. */
        public static final BallPosition NOT_DETECTED = new BallPosition(false, -1, -1, 0, 0, 0);

        /** True if a valid round ball was spotted in this frame; false otherwise. */
        public final boolean detected;
        /** Left-to-right center position of the ball in pixels (0 = left edge, 320 = right edge). */
        public final double x;       // centroid X, 320x240 space
        /** Top-to-bottom center position of the ball in pixels (0 = top edge, 240 = bottom edge). */
        public final double y;       // centroid Y, 320x240 space
        /** Radius (in pixels) of the circle drawn around the detected ball. */
        public final double radius;  // enclosing circle radius, 320x240 space
        /** Total number of pixels inside the detected ball's outline (bigger = closer ball). */
        public final double area;    // contour area, 320x240 space
        /** Exact system timestamp (in nanoseconds) when this frame finished processing. */
        public final long timestampNanos; // System.nanoTime() when this frame was processed

        /**
         * Creates a new immutable BallPosition snapshot.
         *
         * @param detected       true if a ball was found, false if not.
         * @param x              horizontal center pixel (320x240 space).
         * @param y              vertical center pixel (320x240 space).
         * @param radius         enclosing circle radius in pixels.
         * @param area           blob area in pixels.
         * @param timestampNanos System.nanoTime() timestamp when processed.
         */
        public BallPosition(boolean detected, double x, double y, double radius, double area, long timestampNanos) {
            this.detected = detected;
            this.x = x;
            this.y = y;
            this.radius = radius;
            this.area = area;
            this.timestampNanos = timestampNanos;
        }

        /**
         * Age of this detection in milliseconds.
         * Lets the OpMode tell if the camera data is fresh or if the camera froze.
         *
         * @return milliseconds elapsed since this snapshot was created.
         */
        public double ageMs() {
            return (System.nanoTime() - timestampNanos) / 1e6;
        }
    }

    // OpenCV matrices declared once at the class level to prevent memory leaks
    /**
     * Reusable image buffers ("whiteboards") for each step of OpenCV processing.
     * Reusing the same Mat objects every frame instead of creating brand-new ones 30 times
     * per second prevents the Control Hub from running out of memory.
     */
    private final Mat workingMat = new Mat();
    /** Reusable buffer holding the gently blurred copy of the camera image. */
    private final Mat blurredMat = new Mat();
    /** Reusable buffer holding the image converted from RGB into HSV color format. */
    private final Mat hsvMat = new Mat();
    /** Reusable black-and-white mask where white pixels match the ball's color range. */
    private final Mat mask = new Mat();
    /** Reusable buffer required by OpenCV's findContours() to store contour relationships. */
    private final Mat hierarchy = new Mat();
    /** Small 5x5 round "paintbrush" kernel used to erase tiny speckles and fill small glare holes. */
    private final Mat morphKernel = Imgproc.getStructuringElement(Imgproc.MORPH_ELLIPSE, new Size(5, 5));

    // Target 320x240 size
    /** Target image dimensions (320x240) used when shrinking larger camera frames. */
    private final Size targetSize = new Size(PROCESS_WIDTH, PROCESS_HEIGHT);
    /** Kernel size (5x5 pixels) for the Gaussian blur filter that smooths out camera grain. */
    private final Size blurSize = new Size(5, 5);

    /** Reusable OpenCV color container holding the lower HSV bound [H_LOW, S_LOW, V_LOW]. */
    private final Scalar lowerBound = new Scalar(0, 0, 0);
    /** Reusable OpenCV color container holding the upper HSV bound [H_HIGH, S_HIGH, V_HIGH]. */
    private final Scalar upperBound = new Scalar(0, 0, 0);

    // Single volatile reference guarantees atomic updates and reads across threads
    /** Latest ball location snapshot shared safely between the background camera thread and OpMode thread. */
    private volatile BallPosition currentPosition = BallPosition.NOT_DETECTED;

    /** Diagnostic HSV reading of the exact center crosshair pixel (for tuning color bounds). */
    private volatile double[] centerHsv = null;
    /** Diagnostic raw RGB/RGBA reading of the exact center crosshair pixel before HSV conversion. */
    private volatile double[] centerRaw = null;
    /** Number of color channels in the raw camera image (usually 3 for RGB or 4 for RGBA). */
    private volatile int centerChannels = 0;
    /** Diagnostic HSV reading right at the center of the detected ball (or null if none found). */
    private volatile double[] blobHsv = null;

    /** Green outline pen used to draw a ring around the detected ball on the camera preview. */
    private final Paint circlePaint = new Paint();
    /** Red dot pen used to mark the exact center of the detected ball on the camera preview. */
    private final Paint centerPaint = new Paint();
    /** White pen used to draw the aiming crosshair in the middle of the camera preview. */
    private final Paint crossPaint = new Paint();

    /**
     * Called once by VisionPortal when the camera starts up.
     * Sets the colors and styles of the drawing pens used for the live preview overlay.
     *
     * @param width       camera frame width in pixels.
     * @param height      camera frame height in pixels.
     * @param calibration lens calibration info provided by VisionPortal.
     */
    @Override
    public void init(int width, int height, CameraCalibration calibration) {
        circlePaint.setColor(Color.GREEN);
        circlePaint.setStyle(Paint.Style.STROKE);
        circlePaint.setAntiAlias(true);
        centerPaint.setColor(Color.RED);
        centerPaint.setStyle(Paint.Style.FILL);
        centerPaint.setAntiAlias(true);
        crossPaint.setColor(Color.WHITE);
        crossPaint.setStyle(Paint.Style.STROKE);
    }

    /**
     * Runs automatically on every single webcam frame in a background thread.
     *
     * Finds the largest round blob matching the HSV color range, saves its coordinates into
     * currentPosition for the OpMode to read, frees temporary OpenCV memory, and returns the
     * circle's pixel coordinates so onDrawFrame() can draw a green ring around the ball.
     *
     * @param frame            the latest camera image from the webcam.
     * @param captureTimeNanos timestamp when the webcam captured this frame.
     * @return a 3-number array {centerX, centerY, radius} for drawing on the preview,
     *         or an empty array if no ball was detected.
     */
    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        long processedAt = System.nanoTime(); // same clock as ageMs()

        // 1. DECIMATE / ENSURE 320x240 RESOLUTION WITHOUT ALIASING MEMORY
        Mat inputMat = frame;
        if (frame.cols() != PROCESS_WIDTH || frame.rows() != PROCESS_HEIGHT) {
            Imgproc.resize(frame, workingMat, targetSize, 0, 0, Imgproc.INTER_AREA);
            inputMat = workingMat;
        }
        // Scale factor to map 320x240 coordinates back onto the original frame for drawing
        double scaleX = frame.cols() / (double) PROCESS_WIDTH;
        double scaleY = frame.rows() / (double) PROCESS_HEIGHT;

        // 2. BLUR IN RGB FIRST, THEN CONVERT TO HSV
        Imgproc.GaussianBlur(inputMat, blurredMat, blurSize, 0);
        Imgproc.cvtColor(blurredMat, hsvMat, Imgproc.COLOR_RGB2HSV);

        // 3. THRESHOLD COLOR (bounds re-read each frame so static tuning values apply live)
        lowerBound.set(new double[]{H_LOW, S_LOW, V_LOW});
        upperBound.set(new double[]{H_HIGH, S_HIGH, V_HIGH});
        Core.inRange(hsvMat, lowerBound, upperBound, mask);

        // 4. CLEAN MASK: open removes speckle, close fills glare holes in the ball
        Imgproc.morphologyEx(mask, mask, Imgproc.MORPH_OPEN, morphKernel);
        Imgproc.morphologyEx(mask, mask, Imgproc.MORPH_CLOSE, morphKernel);

        // 5. FIND CONTOURS
        List<MatOfPoint> contours = new ArrayList<>();
        Imgproc.findContours(mask, contours, hierarchy, Imgproc.RETR_EXTERNAL, Imgproc.CHAIN_APPROX_SIMPLE);

        double bestArea = 0;
        MatOfPoint bestContour = null;
        double bestRadius = 0;

        MatOfPoint2f contour2f = new MatOfPoint2f();
        Point circleCenter = new Point();
        float[] circleRadius = new float[1];

        for (MatOfPoint contour : contours) {
            double area = Imgproc.contourArea(contour);
            if (area < MIN_AREA || area <= bestArea) continue;

            // Shape filter: reject non-round blobs (tape, field elements, etc.)
            contour.convertTo(contour2f, CvType.CV_32F);
            double perimeter = Imgproc.arcLength(contour2f, true);
            if (perimeter <= 0) continue;
            double circularity = 4 * Math.PI * area / (perimeter * perimeter);
            if (circularity < MIN_CIRCULARITY) continue;

            Imgproc.minEnclosingCircle(contour2f, circleCenter, circleRadius);
            bestArea = area;
            bestContour = contour;
            bestRadius = circleRadius[0];
        }
        contour2f.release();

        // 6. CALCULATE CENTER COORDINATES ATOMICALLY
        BallPosition result = BallPosition.NOT_DETECTED;
        if (bestContour != null) {
            Moments moments = Imgproc.moments(bestContour);
            if (moments.get_m00() != 0) {
                double centerX = moments.get_m10() / moments.get_m00();
                double centerY = moments.get_m01() / moments.get_m00();
                result = new BallPosition(true, centerX, centerY, bestRadius, bestArea, processedAt);
            }
        }
        if (!result.detected) {
            // Still timestamp "not detected" so the OpMode can tell the camera is alive
            result = new BallPosition(false, -1, -1, 0, 0, processedAt);
        }
        currentPosition = result;

        // Diagnostics: HSV of the frame center and of the detected blob's centroid,
        // so the real ball / false-target colors can be read off in telemetry.
        centerHsv = pixelHsv((int) (PROCESS_HEIGHT / 2.0), (int) (PROCESS_WIDTH / 2.0));
        int cr = (int) (PROCESS_HEIGHT / 2.0), cc = (int) (PROCESS_WIDTH / 2.0);
        centerRaw = (cr < inputMat.rows() && cc < inputMat.cols()) ? inputMat.get(cr, cc) : null;
        centerChannels = inputMat.channels();
        blobHsv = result.detected ? pixelHsv((int) result.y, (int) result.x) : null;

        // Release contour native memory
        for (MatOfPoint contour : contours) {
            contour.release();
        }

        // Pass a draw snapshot (original-frame pixel coords) to onDrawFrame
        if (result.detected) {
            return new double[]{result.x * scaleX, result.y * scaleY, result.radius * (scaleX + scaleY) / 2.0};
        }
        return new double[0];
    }

    /**
     * Safely reads the HSV color values of a single pixel inside hsvMat without crashing
     * if the row or column is outside the image edges.
     *
     * @param row vertical pixel coordinate (Y).
     * @param col horizontal pixel coordinate (X).
     * @return a 3-element {H, S, V} array, or null if out of bounds.
     */
    private double[] pixelHsv(int row, int col) {
        if (row < 0 || col < 0 || row >= hsvMat.rows() || col >= hsvMat.cols()) return null;
        return hsvMat.get(row, col);
    }

    /**
     * Raw channel values of the frame center pixel as delivered by the camera (before HSV), or null.
     *
     * @return raw pixel color values at the center crosshair, or null if not available yet.
     */
    public double[] getCenterRaw() { return centerRaw; }

    /**
     * Number of channels in the incoming frame (3 = RGB, 4 = RGBA).
     *
     * @return channel count of the camera frame.
     */
    public int getChannels() { return centerChannels; }

    /**
     * HSV (H 0-180, S 0-255, V 0-255) of the frame center pixel, or null.
     * Useful for aiming the white crosshair at your ball to discover its HSV numbers!
     *
     * @return {H, S, V} array at the center of the screen, or null if not available yet.
     */
    public double[] getCenterHsv() { return centerHsv; }

    /**
     * HSV of the detected blob's centroid pixel, or null if nothing detected.
     *
     * @return {H, S, V} array at the center of the spotted ball, or null if no ball is detected.
     */
    public double[] getBlobHsv() { return blobHsv; }

    /**
     * Draws visual helpers directly on top of the live camera preview (shown on Driver Station
     * Camera Stream or HDMI monitor):
     *   - A white "+" crosshair dead center so you can sample a ball's HSV color.
     *   - A green circle and red center dot on top of the detected ball.
     *
     * @param canvas               Android drawing canvas for the preview overlay.
     * @param onscreenWidth        width of the preview area on screen.
     * @param onscreenHeight       height of the preview area on screen.
     * @param scaleBmpPxToCanvasPx scale factor converting camera pixels to screen pixels.
     * @param scaleCanvasDensity   screen density scale so line thicknesses look consistent.
     * @param userContext          the double[] snapshot returned by processFrame().
     */
    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight, float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {
        // Crosshair at frame center: aim the ball here and read "Center HSV" in telemetry
        float mx = onscreenWidth / 2f, my = onscreenHeight / 2f;
        float arm = 10 * scaleCanvasDensity;
        crossPaint.setStrokeWidth(2 * scaleCanvasDensity);
        canvas.drawLine(mx - arm, my, mx + arm, my, crossPaint);
        canvas.drawLine(mx, my - arm, mx, my + arm, crossPaint);

        if (!(userContext instanceof double[])) return;
        double[] d = (double[]) userContext;
        if (d.length < 3) return;
        float cx = (float) (d[0] * scaleBmpPxToCanvasPx);
        float cy = (float) (d[1] * scaleBmpPxToCanvasPx);
        float r = (float) (d[2] * scaleBmpPxToCanvasPx);

        circlePaint.setStrokeWidth(3 * scaleCanvasDensity);
        canvas.drawCircle(cx, cy, r, circlePaint);
        canvas.drawCircle(cx, cy, 4 * scaleCanvasDensity, centerPaint);
    }

    // Atomic getter for the OpMode to read
    /**
     * Returns the most recent frozen BallPosition snapshot for your OpMode to use.
     * Safe to call at any time from your main OpMode loop.
     *
     * @return the latest BallPosition (check ball.detected to see if a ball was found).
     */
    public BallPosition getBallPosition() {
        return currentPosition;
    }
}
