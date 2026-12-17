package org.firstinspires.ftc.teamcode.tests.auto;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.subsystems.OdometrySubsystem;
import org.firstinspires.ftc.teamcode.subsystems.drive.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.util.Constants;
import org.firstinspires.ftc.teamcode.util.pathing.HeadingFunction;
import org.firstinspires.ftc.teamcode.util.pathing.Trajectory;
import org.firstinspires.ftc.teamcode.util.pathing.types.Bezier;
import org.firstinspires.ftc.teamcode.util.pathing.types.TrajectoryType;
import org.firstinspires.ftc.teamcode.util.types.Point;

public class AutoTest extends OpMode {

    private OdometrySubsystem odo;
    private MecanumDriveSubsystem drivetrain;

    private Bezier path1 = new Bezier(0.01, new Point(0.0, 0.0), new Point(0.0, 20.0));
    private Trajectory traj1 = new Trajectory(0.01,
            path1,
            new HeadingFunction(0.01).setTangential(path1),
            Constants.Mechanics.maxVelocity,
            Constants.Mechanics.maxAcceleration,
            TrajectoryType.STOP,
            0.5);

//    private Command followPathCommand = new FollowPathCommand(
//            new PathFollower(0.01,
//                new Pose(),
//                0.5,
//                0.5,
//                Constants.Mechanics.maxVelocity,
//                Constants.Mechanics.maxVelocity),
//            odo,
//            drivetrain,
//            Constants.Control.feedforwardY,
//            Constants.Control.feedforwardX,
//            Constants.Control.feedforwardH,
//            );

    @Override
    public void init() {
        odo = new OdometrySubsystem(hardwareMap);
        drivetrain = new MecanumDriveSubsystem(hardwareMap);

        path1.build();
        traj1.build();
    }

    @Override
    public void loop() {

    }
}
