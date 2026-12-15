package org.firstinspires.ftc.teamcode.tests;

import com.arcrobotics.ftclib.command.CommandScheduler;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.commands.auto.FollowPathCommand;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.OdometrySubsystem;
import org.firstinspires.ftc.teamcode.util.control.Feedforward;
import org.firstinspires.ftc.teamcode.util.control.PID;
import org.firstinspires.ftc.teamcode.util.pathing.HeadingFunction;
import org.firstinspires.ftc.teamcode.util.pathing.PathFollower;
import org.firstinspires.ftc.teamcode.util.pathing.types.Bezier;
import org.firstinspires.ftc.teamcode.util.pathing.types.TrajectoryType;
import org.firstinspires.ftc.teamcode.util.types.Pose;

@Autonomous(name = "AutoTest")
public class AutoTest extends OpMode{
    @Override
    public void init() {
        MecanumDriveSubsystem driveTrain = new MecanumDriveSubsystem(hardwareMap);
        OdometrySubsystem odometry = new OdometrySubsystem(hardwareMap);
        Pose[] path = {new Pose(0.0,0.0,0.0),
                        new Pose(10.0,0.0, 0.0),
                        new Pose(10.0, 10.0, Math.PI/2.0)};

        Feedforward moveF = new Feedforward(1.0, 1.0, 1.0);
        Feedforward turnF = new Feedforward(1.0, 1.0, 1.0);
        Feedforward strafeF = new Feedforward(1.0, 1.0, 1.0);

        PID movePID = new PID(0.8, 0.1, 0);
        PID turnPID = new PID(0.8, 0.1, 0);
        PID strafePID = new PID(0.8, 0.1, 0);

        final double RESOLUTION = 0.5;

        PathFollower follower = new PathFollower(RESOLUTION, path[0], 0.5, 0.5, new Pose(1,1,Math.PI/4.0), new Pose(0.5, 0.5, Math.PI/8.0));
        follower.add(new Bezier(RESOLUTION, path[0].toPoint(), path[1].toPoint(), path[2].toPoint()),
                    new HeadingFunction(RESOLUTION), TrajectoryType.THROUGH);

        driveTrain.setDefaultCommand(new FollowPathCommand(follower, odometry, driveTrain, moveF, turnF, strafeF, movePID, turnPID, strafePID));
    }

    @Override
    public void loop() {
        CommandScheduler.getInstance().run();
    }
}
