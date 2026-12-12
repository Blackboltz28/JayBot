package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.commands.cameras.WebcamRunCommand;
import org.firstinspires.ftc.teamcode.subsystems.WebcamSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.internal.TelemetrySubsystem;

public class CameraTest extends OpMode
{
    private WebcamSubsystem webcam;

    @Override
    public void init()
    {
        TelemetrySubsystem.init(telemetry);
        webcam = new WebcamSubsystem(hardwareMap);
        webcam.setDefaultCommand(new WebcamRunCommand(webcam));
        webcam.getCurrentTag();
    }

    public void loop()
    {
        webcam.getCurrentTag();
        TelemetrySubsystem.addData("ID: ", webcam.getCurrentTagID());
    }

    public void stop(){return;}
}
