package org.firstinspires.ftc.teamcode.commands.drive;

import com.arcrobotics.ftclib.command.CommandBase;
import com.arcrobotics.ftclib.command.SubsystemBase;

import org.firstinspires.ftc.teamcode.subsystems.drive.DriveSubsystemBase;

import java.util.function.DoubleSupplier;

public class DriveRobotCentricCommand extends CommandBase {

    private final DriveSubsystemBase driveSystem;
    private final DoubleSupplier moveSupplier, turnSupplier, strafeSupplier;

    public DriveRobotCentricCommand(
            DriveSubsystemBase driveSubsystem,
            DoubleSupplier moveSupplier,
            DoubleSupplier turnSupplier,
            DoubleSupplier strafeSupplier
    ) {
        this.driveSystem = driveSubsystem;
        this.moveSupplier = moveSupplier;
        this.turnSupplier = turnSupplier;
        this.strafeSupplier = strafeSupplier;

        addRequirements(driveSubsystem);
    }

    @Override
    public void execute() {
        driveSystem.drive(moveSupplier.getAsDouble(),
                          turnSupplier.getAsDouble(),
                          strafeSupplier.getAsDouble());
    }
}
