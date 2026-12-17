package org.firstinspires.ftc.teamcode.commands.cameras;

import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.cameras.LimelightSubsystem;

public class LimelightRunCommand extends CommandBase{
    private final LimelightSubsystem limeSystem;
    public LimelightRunCommand(LimelightSubsystem lime){
        this.limeSystem = lime;
        addRequirements(lime);
    }

    @Override
    public void execute(){
        limeSystem.getPythonResult();
    }
}
