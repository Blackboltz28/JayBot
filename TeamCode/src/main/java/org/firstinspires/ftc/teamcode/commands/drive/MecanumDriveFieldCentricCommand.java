package org.firstinspires.ftc.teamcode.commands.drive;

import com.arcrobotics.ftclib.command.CommandBase;
import com.arcrobotics.ftclib.drivebase.MecanumDrive;
import com.arcrobotics.ftclib.drivebase.RobotDrive;
import com.arcrobotics.ftclib.geometry.Vector2d;

import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.OdometrySubsystem;

import java.util.function.DoubleSupplier;

public class MecanumDriveFieldCentricCommand extends CommandBase {

    private final MecanumDriveSubsystem  driveSystem;
    private final OdometrySubsystem odometrySubsystem;
    private final DoubleSupplier moveSupplier, turnSupplier, strafeSupplier;

    public MecanumDriveFieldCentricCommand(
            MecanumDriveSubsystem driveSubsystem,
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

    }

    @Override
    public void execute() {
        double move = moveSupplier.getAsDouble(), turn = turnSupplier.getAsDouble(), strafe = strafeSupplier.getAsDouble();

        Vector2d input = new Vector2d(strafe, move);
        input = input.rotateBy(-odometrySubsystem.getPosition().heading); // Robot angle

        double theta = input.angle();

        double frontLeftPower, frontRightPower, backLeftPower, backRightPower;
        frontLeftPower = Math.sin(theta + Math.PI / 4.0);
        frontRightPower = Math.sin(theta - Math.PI / 4.0);
        backLeftPower = Math.sin(theta - Math.PI / 4.0);
        backRightPower = Math.sin(theta + Math.PI / 4.0);

        double maxMagnitude = Math.max(frontLeftPower, Math.max(frontRightPower, Math.max(backLeftPower, backRightPower)));
        frontLeftPower *= input.magnitude() / maxMagnitude;
        frontRightPower *= input.magnitude() / maxMagnitude;
        backLeftPower *= input.magnitude() / maxMagnitude;
        backRightPower *= input.magnitude() / maxMagnitude;

        frontLeftPower += turn;
        frontRightPower -= turn;
        backLeftPower += turn;
        backRightPower -= turn;

        maxMagnitude = Math.max(frontLeftPower, Math.max(frontRightPower, Math.max(backLeftPower, backRightPower)));
        frontLeftPower /= maxMagnitude;
        frontRightPower /= maxMagnitude;
        backLeftPower /= maxMagnitude;
        backRightPower /= maxMagnitude;


        driveSystem.driveMotors(frontLeftPower, frontRightPower, backLeftPower, backRightPower);
    }
}
