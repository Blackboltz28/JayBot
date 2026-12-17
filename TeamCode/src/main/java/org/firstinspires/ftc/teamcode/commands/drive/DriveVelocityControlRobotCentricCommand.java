package org.firstinspires.ftc.teamcode.commands.drive;

import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.drive.DriveSubsystemBase;
import org.firstinspires.ftc.teamcode.subsystems.drive.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.OdometrySubsystem;
import org.firstinspires.ftc.teamcode.util.control.Feedforward;
import org.firstinspires.ftc.teamcode.util.control.PID;
import org.firstinspires.ftc.teamcode.util.types.Pose;

import java.util.function.DoubleSupplier;

public class DriveVelocityControlRobotCentricCommand extends CommandBase {

    private final DriveSubsystemBase driveSubsystem;
    private final OdometrySubsystem odo;
    private final DoubleSupplier moveSupplier, turnSupplier, strafeSupplier;
    private final Pose maxVel;

    private final Feedforward moveFF, turnFF, strafeFF; // Feedforwards
    private final PID movePID, turnPID, strafePID; // Velocity PIDs

    public DriveVelocityControlRobotCentricCommand(
            DriveSubsystemBase driveSubsystem,
            OdometrySubsystem odometrySubsystem,
            DoubleSupplier moveSupplier,
            DoubleSupplier turnSupplier,
            DoubleSupplier strafeSupplier,
            Pose maxVelocity,
            Feedforward moveFF,
            Feedforward turnFF,
            Feedforward strafeFF,
            PID movePID,
            PID turnPID,
            PID strafePID
    ) {
        this.driveSubsystem = driveSubsystem;
        this.odo = odometrySubsystem;

        this.moveSupplier = moveSupplier;
        this.turnSupplier = turnSupplier;
        this.strafeSupplier = strafeSupplier;

        this.maxVel = maxVelocity; // Maximum move, turn, & strafe velocities

        this.moveFF = moveFF;
        this.turnFF = turnFF;
        this.strafeFF = strafeFF;

        this.movePID = movePID;
        this.turnPID = turnPID;
        this.strafePID = strafePID;

        addRequirements(driveSubsystem);
    }

    @Override
    public void execute() {
        // Robot-Centric Joystick Controls
        double targetMoveVel   = moveSupplier.getAsDouble() * maxVel.x;
        double targetTurnVel   = turnSupplier.getAsDouble() * maxVel.heading;
        double targetStrafeVel = strafeSupplier.getAsDouble() * maxVel.y;

        Pose relativeVel = odo.getVelocity().rotate(-odo.getPosition().heading); // Robot-relative Velocity

        double move, turn, strafe;

        move   = movePID.run(relativeVel.x, targetMoveVel)       + moveFF.run(targetMoveVel);
        turn   = turnPID.run(relativeVel.heading, targetTurnVel) + turnFF.run(targetTurnVel);
        strafe = strafePID.run(relativeVel.y, targetStrafeVel)   + strafeFF.run(targetStrafeVel);

        driveSubsystem.drive(move, turn, strafe);
    }
}
