package org.firstinspires.ftc.teamcode.vision;

import android.util.Size;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import java.util.List;

/**
 * Helper class that acts as the robot's "eyes" for finding AprilTags.
 *
 * What is an AprilTag?
 * An AprilTag is like a QR code printed on the bottom of the hive. Because the camera knows
 * the exact real-world size of each tag, the FTC SDK can calculate the tag's ID number,
 * distance, left/right bearing angle, and tilt (roll/pitch/yaw) in 3D space.
 *
 * How this class works:
 *   - VisionPortal connects to the USB webcam ("Webcam 1") and streams live video.
 *   - AprilTagProcessor scans every video frame for our custom BioBuzz tags (IDs 30 to 45).
 *   - Other OpModes (like AutoAlign) simply call getDetections() to check what tags the camera sees
 */
public class AprilTagDetection {

    /** The vision "brain" that searches each camera picture for AprilTags and calculates their 3D position. */
    private AprilTagProcessor aprilTag;
    /** The video pipeline that connects to the USB webcam and feeds frames into the AprilTag processor. */
    private VisionPortal visionPortal;

    // --- MEASURE YOUR PRINTED TAGS ---
    // Enter the exact width of the black square of your printed tags in inches.
    // The SDK needs this exact number to calculate distance and bearing angles.
    private final double TAG_SIZE_INCHES = 5.1;

    /**
     * Sets up the custom BioBuzz AprilTag dictionary (IDs 30-45), configures camera calibration
     * and mounting offsets, and starts streaming from "Webcam 1" at 320x240 resolution.
     *
     * Note on decimation (set to 2):
     * Decimation shrinks the image in half before scanning so the processor runs much faster
     * (higher FPS), while still easily spotting tags at normal field distances.
     *
     * @param hardwareMap the robot's HardwareMap used to look up "Webcam 1".
     */
    public void initAprilTag(HardwareMap hardwareMap) {

        // 1. Build the custom BioBuzz tag library (Tags 30-45)
        AprilTagLibrary.Builder libraryBuilder = new AprilTagLibrary.Builder();

        // Loop through and automatically register your Red and Blue team IDs
        for (int id = 30; id <= 45; id++) {
            libraryBuilder.addTag(id, "BioBuzz Tag " + id, TAG_SIZE_INCHES, DistanceUnit.INCH);
        }

        AprilTagLibrary bioBuzzLibrary = libraryBuilder.build();

        //offset

        double camOffsetX = 0.0;
        double camOffsetY = 0.0;
        double camOffsetZ = 0.0;

        Position cameraPosition = new Position(DistanceUnit.INCH, camOffsetX, camOffsetY, camOffsetZ, 0);
        YawPitchRollAngles cameraOrientation = new YawPitchRollAngles(AngleUnit.DEGREES, 0, 0, 0, 0);

        //offset

        // 2. Initialize the AprilTag Processor with the custom library
        aprilTag = new AprilTagProcessor.Builder()
                .setLensIntrinsics(270.260, 260.270, 173.207, 120.382)
                .setTagLibrary(bioBuzzLibrary) // <-- Tells SDK to use your BioBuzz tags
                .setCameraPose(cameraPosition, cameraOrientation)
                .build();

        aprilTag.setDecimation(1);

        // 3. Start the Vision Portal
        VisionPortal.Builder builder = new VisionPortal.Builder();
        builder.setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"));
        builder.setCameraResolution(new Size(320, 240));
        builder.setStreamFormat(VisionPortal.StreamFormat.MJPEG);
        builder.addProcessor(aprilTag);
        visionPortal = builder.build();
    }

    /**
     * Returns the list of all AprilTags the camera sees right now.
     *
     * @return a list of detected AprilTags (empty if none are visible),
     *         or null if initAprilTag() has not been called yet.
     */
    public List<org.firstinspires.ftc.vision.apriltag.AprilTagDetection> getDetections() {
        if (aprilTag != null) {
            return aprilTag.getDetections();
        }
        return null;
    }

    //camera fps
    /**
     * Returns how many frames per second (FPS) the camera is currently processing.
     * Higher FPS means the robot reacts more smoothly.
     *
     * @return current camera frame rate in FPS, or 0.0 if the camera portal is not running.
     */
    public float getCameraFps() {
        if (visionPortal != null) {
            return visionPortal.getFps();
        }
        return 0.0f;
    }
    //camera fps code end

    /**
     * Safely shuts down the webcam and frees camera resources when vision is no longer needed.
     * Closing the portal saves CPU power and battery when you are done detecting tags.
     */
    public void closePortal() {
        if (visionPortal != null) {
            visionPortal.close();
        }
    }
}
