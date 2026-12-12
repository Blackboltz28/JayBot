package org.firstinspires.ftc.teamcode.commands.auto;

import com.arcrobotics.ftclib.command.CommandBase;
import com.arcrobotics.ftclib.trajectory.Trajectory;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.OdometrySubsystem;
import org.firstinspires.ftc.teamcode.util.control.Feedforward;
import org.firstinspires.ftc.teamcode.util.control.PID;
import org.firstinspires.ftc.teamcode.util.pathing.PathFollower;
import org.firstinspires.ftc.teamcode.util.pathing.types.Profile;
import org.firstinspires.ftc.teamcode.util.pathing.types.TrajectoryType;
import org.firstinspires.ftc.teamcode.util.types.Pose;

public class FollowPathCommand extends CommandBase {
    private final PathFollower follower;
    private final OdometrySubsystem odometry;
    private final MecanumDriveSubsystem driveSubsystem;
    private final Feedforward moveFF, turnFF, strafeFF;
    private final PID movePID, turnPID, strafePID;
    private long startTime;
    private long duration;

    public FollowPathCommand(PathFollower follower,
                             OdometrySubsystem odometry,
                             MecanumDriveSubsystem driveSubsystem,
                             Feedforward moveFF,
                             Feedforward turnFF,
                             Feedforward strafeFF,
                             PID movePID,
                             PID turnPID,
                             PID strafePID) {
        this.follower = follower;
        this.odometry = odometry;
        this.driveSubsystem = driveSubsystem;

        this.moveFF = moveFF;
        this.turnFF = turnFF;
        this.strafeFF = strafeFF;

        this.movePID = movePID;
        this.turnPID = turnPID;
        this.strafePID = strafePID;

        addRequirements(driveSubsystem);
    }

    public FollowPathCommand(PathFollower follower,
                             OdometrySubsystem odometry,
                             MecanumDriveSubsystem driveSubsystem,
                             Feedforward moveFF,
                             Feedforward turnFF,
                             Feedforward strafeFF,
                             PID movePID,
                             PID turnPID,
                             PID strafePID,
                             long durationMs) {
        this.follower = follower;
        this.odometry = odometry;
        this.driveSubsystem = driveSubsystem;

        this.moveFF = moveFF;
        this.turnFF = turnFF;
        this.strafeFF = strafeFF;

        this.movePID = movePID;
        this.turnPID = turnPID;
        this.strafePID = strafePID;

        this.duration = durationMs;

        addRequirements(driveSubsystem);
    }

    @Override
    public void initialize() {
        this.startTime = System.nanoTime();
    }

    @Override
    public void execute() {
        Pose currentPosition = odometry.getPosition();

        follower.getCurrentTrajectory().updateDistance(currentPosition);

        Profile profile = follower.getCurrentTrajectory().getProfile(); // Field-Relative Profile
        Pose targetPose = follower.getCurrentTrajectory().getTargetPose(); // Field-Relative Pose

        Pose robotCentricVel = odometry.fieldToRobotCentric(profile.velocity);
        Pose robotCentricAccel = odometry.fieldToRobotCentric(profile.acceleration);

        Pose robotCentricDistance = odometry.fieldToRobotCentric(currentPosition.sub(targetPose));

        double move = movePID.run(robotCentricDistance.x) + moveFF.run(robotCentricVel.x, robotCentricAccel.x);
        double strafe = strafePID.run(robotCentricDistance.y) + strafeFF.run(robotCentricVel.y, robotCentricAccel.y);

        double normalizedHeading = AngleUnit.normalizeRadians(currentPosition.heading);
        double headingError = Math.abs(targetPose.heading - normalizedHeading) < Math.abs(targetPose.heading - normalizedHeading - 2*Math.PI) ? targetPose.heading - normalizedHeading : targetPose.heading - normalizedHeading - 2*Math.PI;

        // turn power only uses
        double turn = turnPID.run(headingError);

        driveSubsystem.drive(move, turn, strafe);
    }

    @Override
    public boolean isFinished() {
        boolean doneWithTrajectory = follower.doneWithCurrentTrajectory(odometry.getPosition());
        TrajectoryType type = follower.getCurrentTrajectory().getType();

        if (doneWithTrajectory && type == TrajectoryType.THROUGH) {
            follower.updateTrajectory();
            return false;
        } else if (doneWithTrajectory && type == TrajectoryType.STOP) {
            follower.updateTrajectory();
            return true;
        } else if (type == TrajectoryType.TIMED && (doneWithTrajectory || (System.nanoTime() - startTime) / 1e6 >= duration)) {
            follower.updateTrajectory();
            return true;
        }

        return false;
    }
}
