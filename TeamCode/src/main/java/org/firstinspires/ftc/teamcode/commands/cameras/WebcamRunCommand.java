package org.firstinspires.ftc.teamcode.commands.cameras;

import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.cameras.WebcamSubsystem;

public class WebcamRunCommand extends CommandBase
{
    private final WebcamSubsystem webcamSystem;

    public WebcamRunCommand(WebcamSubsystem web)
    {
        this.webcamSystem = web;
        addRequirements(webcamSystem);
    }

    @Override
    public void execute()
    {
        webcamSystem.getCurrentTagCluster();
    }
}