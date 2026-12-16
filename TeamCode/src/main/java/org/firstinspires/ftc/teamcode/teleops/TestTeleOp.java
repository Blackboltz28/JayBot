package org.firstinspires.ftc.teamcode.teleops;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RobotContainer;
import org.firstinspires.ftc.teamcode.commands.odometry.UpdateOdometryCommand;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.OdometrySubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.internal.TelemetrySubsystem;
import org.firstinspires.ftc.teamcode.util.projectilemotion.Launch;
import org.firstinspires.ftc.teamcode.util.types.Pair;
@Config
@TeleOp(name = "TeleOp:Summer Robot")
public class TestTeleOp extends OpMode {
    private RobotContainer robot;
    OdometrySubsystem odo;
    Launch launch;
    TurretSubsystem turret;
    FlywheelSubsystem fly;

    public static double x;
    public static double y;
    public static double z;



    @Override
    public void init() {
        CommandScheduler.getInstance().reset();

        TelemetrySubsystem.init(telemetry);
        robot = new RobotContainer(hardwareMap);

        robot.startOdometry();
        robot.initGamepad(gamepad1);
        robot.startCamera();
        robot.startDrive();

    }

    @Override
    public void loop() {
        CommandScheduler.getInstance().run();
//        robot.driveTrain.drive(gamepad1.left_stick_y, -gamepad1.right_stick_x, -gamepad1.left_stick_x, 1.0);
//        robot.intake.setRampPower(gamepad1.right_trigger);
        robot.odometry.displayPosition();
        double turn = launch.solveHeading(x,y,z);
        Pair solveVelocity = launch.solveVelocity(x,y,z);
        double Velocity =  (double) solveVelocity.getSecond();
        turret.setPositionGlobal(odo, turn);


       /* if (gamepad1.left_bumper){
            fly.setVelocity(Velocity);
        }*/
    }

    @Override
    public void stop() {
        CommandScheduler.getInstance().reset();
    }
}

