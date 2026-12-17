package org.firstinspires.ftc.teamcode.tests.auto;

import com.arcrobotics.ftclib.command.CommandScheduler;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.commands.auto.FollowPathCommand;
import org.firstinspires.ftc.teamcode.commands.odometry.UpdateOdometryCommand;
import org.firstinspires.ftc.teamcode.subsystems.OdometrySubsystem;
import org.firstinspires.ftc.teamcode.subsystems.drive.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.util.control.Feedforward;
import org.firstinspires.ftc.teamcode.util.control.PID;
import org.firstinspires.ftc.teamcode.util.pathing.HeadingFunction;
import org.firstinspires.ftc.teamcode.util.pathing.PathFollower;
import org.firstinspires.ftc.teamcode.util.pathing.types.Bezier;
import org.firstinspires.ftc.teamcode.util.pathing.types.TrajectoryType;
import org.firstinspires.ftc.teamcode.util.types.Pose;

@Autonomous(name="AutoTestJ")
public class AutoTestJ extends OpMode{

    @Override
    public void init() {
        MecanumDriveSubsystem driveTrain = new MecanumDriveSubsystem(hardwareMap);
        OdometrySubsystem odometry = new OdometrySubsystem(hardwareMap);

        odometry.setDefaultCommand(new UpdateOdometryCommand(odometry));
        odometry.setPosition(new Pose(0.0, 0.0, 0.0));

        Pose[] path = {new Pose(0.0,0.0,0.0),
                        new Pose(1.0,0.0, Math.PI/2.0),
                        new Pose(1.0, 1.0, Math.PI/2.0)};

        Feedforward moveF = new Feedforward(0.1, 0.1, 0.1);
        Feedforward turnF = new Feedforward(0.1, 0.1, 0.1);
        Feedforward strafeF = new Feedforward(0.1, 0.1, 0.1);

        PID movePID = new PID(0.2, 0.1, 0.3);
        PID turnPID = new PID(0.2, 0.1, 0.3);
        PID strafePID = new PID(0.2, 0.1, 0.3);

        final double RESOLUTION = 0.5;

        PathFollower follower = new PathFollower(RESOLUTION, path[0], 0.01, 0.2, new Pose(0.2,0.2,Math.PI/4.0), new Pose(0.1, 0.1, Math.PI/8.0));
        follower.add(new Bezier(RESOLUTION, path[0].toPoint(), path[1].toPoint(), path[2].toPoint()),
                new HeadingFunction(RESOLUTION), TrajectoryType.THROUGH);
        follower.build();



         FollowPathCommand leader = new FollowPathCommand(follower, odometry, driveTrain, moveF, turnF, strafeF, movePID, turnPID, strafePID);
         leader.schedule();
    }

    @Override
    public void loop() {
        CommandScheduler.getInstance().run();
    }

    @Override
    public void stop(){
        CommandScheduler.getInstance().reset();
    }
}
