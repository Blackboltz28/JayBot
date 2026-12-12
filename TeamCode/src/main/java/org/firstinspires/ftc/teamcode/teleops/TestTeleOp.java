package org.firstinspires.ftc.teamcode.teleops;

import com.arcrobotics.ftclib.command.CommandScheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RobotContainer;
import org.firstinspires.ftc.teamcode.commands.odometry.UpdateOdometryCommand;
import org.firstinspires.ftc.teamcode.subsystems.internal.TelemetrySubsystem;

@TeleOp(name = "TeleOp:Summer Robot")
public class TestTeleOp extends OpMode {
    private RobotContainer robot;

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
    }

    @Override
    public void stop() {
        CommandScheduler.getInstance().reset();
    }
}
