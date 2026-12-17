package org.firstinspires.ftc.teamcode.commands.cameras;

import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.cameras.LimelightSubsystem;

public class LimelightStartCommand extends CommandBase {

    private final LimelightSubsystem limeSystem;
    private final boolean weAreBlue;
    public LimelightStartCommand(LimelightSubsystem lime, boolean areWeBlue){
        this.limeSystem = lime;
        weAreBlue = areWeBlue;
        addRequirements(limeSystem);
    }

    @Override
    public void execute(){
        limeSystem.setTeam(weAreBlue);
    }
}
