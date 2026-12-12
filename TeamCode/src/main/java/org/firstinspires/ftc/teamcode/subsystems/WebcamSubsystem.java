package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

public class WebcamSubsystem extends SubsystemBase
{
    private VisionPortal vision;
    private AprilTagDetection currentTag;
    private AprilTagProcessor tagProcessor;

    public WebcamSubsystem(HardwareMap map)
    {
        tagProcessor = AprilTagProcessor.easyCreateWithDefaults();
        vision = VisionPortal.easyCreateWithDefaults(map.get(WebcamName.class, "Webcam 1"), tagProcessor);
    }
    public AprilTagDetection getCurrentTag()
    {
        currentTag = tagProcessor.getDetections().get(0);
        return currentTag;
    }

    public int getCurrentTagID(){
        return ((AprilTagSingleDetection) currentTag).id;
    }

    public float fps()
    {
        return vision.getFps();
    }
}