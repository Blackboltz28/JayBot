package org.firstinspires.ftc.teamcode.commands.flywheel;

import com.arcrobotics.ftclib.command.CommandBase;


import org.firstinspires.ftc.teamcode.subsystems.FlywheelSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.OdometrySubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.util.projectilemotion.Launch;
import org.firstinspires.ftc.teamcode.util.types.Pair;

public class LaunchHeading extends CommandBase {
    private OdometrySubsystem odo;
    private final TurretSubsystem turret;
    private  final FlywheelSubsystem fly;
    private final double blueXGoalPos;
    private final double blueYGoalPos;
    private final double blueZGoalPos;
    private final double blueXGoalNeg ;
    private final double blueYGoalNeg ;
    private final double blueZGoalNeg ;
    private final double globalPose;
    private final Launch launch;
    private final Pair pair;



    public LaunchHeading(
            Launch launch,
            TurretSubsystem turret,
            double blueXGoalPos,
            double blueYGoalPos,
            double blueZGoalPos,
            double blueXGoalNeg ,
            double blueYGoalNeg ,
            double blueZGoalNeg ,
            double globalPose,
            FlywheelSubsystem fly, Pair pair
    )  {
        this.odo = odo;
        this.turret=turret;
        this.launch=launch;

        this.blueXGoalPos = blueXGoalPos;
        this.blueYGoalPos = blueYGoalPos;
        this.blueZGoalPos = blueZGoalPos;
        this.blueXGoalNeg = blueXGoalNeg ;
        this.blueYGoalNeg  = blueYGoalNeg ;
        this.blueZGoalNeg  = blueZGoalNeg ;
        this.globalPose = globalPose;
        this.fly=fly;
        this.pair = pair;
        addRequirements(turret);
    }
    @Override
    public void execute() {
        if(odo.getPosition().x>0){
            turret.setPositionGlobal(odo, launch.solveHeading(blueXGoalPos,blueYGoalPos,blueZGoalPos));
            Pair velocity = launch.solveVelocity(blueXGoalPos,blueYGoalPos,blueZGoalPos);
            double velocityFinal = (double) velocity.getSecond();
            fly.setVelocity(velocityFinal);
        }
        else{
            turret.setPositionGlobal(odo, launch.solveHeading(blueXGoalNeg,blueYGoalNeg,blueZGoalNeg));
            Pair velocity = launch.solveVelocity(blueXGoalNeg,blueYGoalNeg,blueZGoalNeg);
            double velocityFinal = (double) velocity.getSecond();
            fly.setVelocity(velocityFinal);
        }

    }
}
