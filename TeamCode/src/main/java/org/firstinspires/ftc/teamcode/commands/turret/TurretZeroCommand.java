package org.firstinspires.ftc.teamcode.commands.turret;

import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.OdometrySubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

public class TurretZeroCommand extends CommandBase {
    private TurretSubsystem turret;

    public TurretZeroCommand(TurretSubsystem turret) {
        this.turret = turret;

        addRequirements(turret);
    }

    @Override
    public void execute() {
        turret.setPositionLocal(0.0);
    }
}
