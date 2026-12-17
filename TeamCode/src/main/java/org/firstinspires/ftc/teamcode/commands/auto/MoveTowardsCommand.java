package org.firstinspires.ftc.teamcode.commands.auto;

import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.OdometrySubsystem;
import org.firstinspires.ftc.teamcode.subsystems.drive.DriveSubsystemBase;
import org.firstinspires.ftc.teamcode.subsystems.drive.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.util.control.PID;
import org.firstinspires.ftc.teamcode.util.types.Pose;

public class MoveTowardsCommand extends CommandBase {

    private final OdometrySubsystem odometry;
    private final DriveSubsystemBase drivetrain;
    private final PID movePID, turnPID, strafePID;
    private final Pose target;

    public MoveTowardsCommand(OdometrySubsystem odometry,
                              DriveSubsystemBase drivetrain,
                              PID movePID,
                              PID turnPID,
                              PID strafePID,
                              Pose targetPose) {
        this.odometry = odometry;
        this.drivetrain = drivetrain;

        this.movePID = movePID;
        this.strafePID = strafePID;
        this.turnPID = turnPID;

        this.target = targetPose;
    }

    @Override
    public void execute() {
        Pose robot = odometry.getPosition();

        Pose delta = target.sub(robot); // Change in position

        Pose delta_robot_centric = odometry.fieldToRobotCentric(delta);

        double error_heading = target.heading - robot.heading;

        while (error_heading > Math.PI) {
            error_heading -= 2 * Math.PI;
        }
        while (error_heading < Math.PI) {
            error_heading += 2 * Math.PI;
        }

        double movePower = movePID.run(delta_robot_centric.x);
        double strafePower = strafePID.run(delta_robot_centric.y);
        double turnPower = turnPID.run(error_heading);

        drivetrain.drive(movePower, turnPower, strafePower);
    }
}
