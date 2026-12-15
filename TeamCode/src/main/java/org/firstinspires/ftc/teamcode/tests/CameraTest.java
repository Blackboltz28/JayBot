package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.commands.cameras.LimelightRunCommand;
import org.firstinspires.ftc.teamcode.commands.cameras.WebcamRunCommand;
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.WebcamSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.internal.TelemetrySubsystem;

@TeleOp(name = "CameraTest")
public class CameraTest extends OpMode
{
//    private WebcamSubsystem webcam;
    private LimelightSubsystem limelight;

    @Override
    public void init()
    {
        TelemetrySubsystem.init(telemetry);
//        webcam = new WebcamSubsystem(hardwareMap);
//        webcam.setDefaultCommand(new WebcamRunCommand(webcam));

        limelight = new LimelightSubsystem(hardwareMap);
        limelight.setDefaultCommand(new LimelightRunCommand(limelight));

    }

    @Override
    public void loop()
    {
//        TelemetrySubsystem.addData("ID: ", webcam.getCurrentTagID());
//   TelemetrySubsystem.addData("Pollen X", limelight.getPollenX());
//   TelemetrySubsystem.addData("Pollen Y", limelight.getPollenY());
//        TelemetrySubsystem.addData("Result", limelight.getResult());
        TelemetrySubsystem.addData("Pollen", limelight.getClosestPollen()[0] + " , " + limelight.getClosestPollen()[1]);
    }

    @Override
    public void stop(){return;}
}
