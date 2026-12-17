package org.firstinspires.ftc.teamcode.commands.drive;

import com.arcrobotics.ftclib.command.CommandBase;
import com.arcrobotics.ftclib.geometry.Vector2d;

import org.firstinspires.ftc.teamcode.subsystems.drive.DriveSubsystemBase;
import org.firstinspires.ftc.teamcode.subsystems.drive.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.OdometrySubsystem;

import java.util.function.DoubleSupplier;

public class DriveFieldCentricCommand extends CommandBase {

    private final DriveSubsystemBase  driveSystem;
    private final OdometrySubsystem odometrySubsystem;
    private final DoubleSupplier moveSupplier, turnSupplier, strafeSupplier;

    public DriveFieldCentricCommand(
            DriveSubsystemBase driveSubsystem,
            OdometrySubsystem odometrySubsystem,
            DoubleSupplier moveSupplier,
            DoubleSupplier turnSupplier,
            DoubleSupplier strafeSupplier
    ) {
        this.driveSystem = driveSubsystem;
        this.odometrySubsystem = odometrySubsystem;

        this.moveSupplier = moveSupplier;
        this.turnSupplier = turnSupplier;
        this.strafeSupplier = strafeSupplier;

        addRequirements(driveSubsystem);
    }

    @Override
    public void execute() {
        double move = moveSupplier.getAsDouble();
        double turn = turnSupplier.getAsDouble();
        double strafe = strafeSupplier.getAsDouble();

        Vector2d input = new Vector2d(strafe, move);
        input = input.rotateBy(Math.toDegrees(-odometrySubsystem.getPosition().heading)); // Robot angle

        driveSystem.drive(input.getY(), turn, input.getX());
    }
}
