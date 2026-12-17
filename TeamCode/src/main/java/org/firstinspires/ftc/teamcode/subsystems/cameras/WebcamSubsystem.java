package org.firstinspires.ftc.teamcode.subsystems.cameras;

import android.util.Size;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

public class WebcamSubsystem extends SubsystemBase
{
    private VisionPortal vision;
    private AprilTagDetection currentTag;
    private AprilTagProcessor tagProcessor;

    public WebcamSubsystem(HardwareMap map)
    {
        tagProcessor = AprilTagProcessor.easyCreateWithDefaults();
        VisionPortal.Builder builder = new VisionPortal.Builder();

        builder.setCamera(map.get(WebcamName.class, "Webcam 1"));
        builder.setCameraResolution(new Size(1280, 800));
        builder.setStreamFormat(VisionPortal.StreamFormat.MJPEG);
        builder.enableLiveView(true);

        vision = builder.build();
    }

    public WebcamSubsystem(HardwareMap map, String name)
    {
        tagProcessor = AprilTagProcessor.easyCreateWithDefaults();
        VisionPortal.Builder builder = new VisionPortal.Builder();

        builder.setCamera(map.get(WebcamName.class, name));
        builder.setCameraResolution(new Size(1280, 800));
        builder.setStreamFormat(VisionPortal.StreamFormat.MJPEG);
        builder.enableLiveView(true);

        vision = builder.build();
    }

    //How we get identify if hive is tilted
    public String getCurrentTagCluster()
    {
        String currentTagCluster = "";

        //If nothing is detected
        if(tagProcessor.getDetections().isEmpty()){
            return "none";
        }

        // Step through the list of detections and display info for each one.
        for (AprilTagDetection detection : tagProcessor.getDetections()) {
            // Check if the object is an AprilTagClusterDetection
            if (detection instanceof AprilTagClusterDetection)
            {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                currentTagCluster = cluster.metadata.name;
            }
        }

        return currentTagCluster;

    }

    public float fps()
    {
        return vision.getFps();
    }
}