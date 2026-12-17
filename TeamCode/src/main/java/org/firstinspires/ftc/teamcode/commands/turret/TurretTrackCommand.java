package org.firstinspires.ftc.teamcode.commands.turret;

import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.OdometrySubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

public class TurretTrackCommand extends CommandBase {

    private TurretSubsystem turret;
    private OdometrySubsystem odo;

    public TurretTrackCommand(TurretSubsystem turret, OdometrySubsystem odo) {
        this.turret = turret;
        this.odo = odo;

        addRequirements(turret);
    }

    @Override
    public void execute() {
        turret.setPositionGlobal(odo, 0.0);
//        turret.setPositionLocal(0.0);
    }
}
