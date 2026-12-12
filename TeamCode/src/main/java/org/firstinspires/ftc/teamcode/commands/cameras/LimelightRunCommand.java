package org.firstinspires.ftc.teamcode.commands.cameras;

import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem;

public class LimelightRunCommand extends CommandBase{
    private final LimelightSubsystem limeSystem;
    public LimelightRunCommand(LimelightSubsystem lime){
        this.limeSystem = lime;
        addRequirements(lime);
    }

    @Override
    public void execute(){
        if(limeSystem.areWeBlue())
            limeSystem.setPipeline(3);
        else
            limeSystem.setPipeline(4);

        limeSystem.setClosestNectar(limeSystem.getResult().getPythonOutput());

        limeSystem.setPipeline(2);
        limeSystem.setClosestPollen(limeSystem.getResult().getPythonOutput());
        limeSystem.setPipeline(1);
    }
}
