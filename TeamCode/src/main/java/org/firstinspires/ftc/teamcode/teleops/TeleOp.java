package org.firstinspires.ftc.teamcode.teleops;

import com.arcrobotics.ftclib.command.CommandScheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.RobotContainer;
import org.firstinspires.ftc.teamcode.subsystems.internal.TelemetrySubsystem;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "TeleOp:TeleOp")
public class TeleOp extends OpMode {
    private RobotContainer robot;

    @Override
    public void init() {
        CommandScheduler.getInstance().reset();

        TelemetrySubsystem.init(telemetry);
        robot = new RobotContainer(hardwareMap);

        robot.initGamepad(gamepad1);
        robot.initGamepad(gamepad2);

        robot.startOdometry();
        robot.startDrive();
    }

    @Override
    public void loop() {
        robot.loopGamepad();
        robot.loopIntake();
        robot.loopTransfer();
        robot.loopFlywheel();
        robot.loopRamp();
        robot.loopTurret();
        robot.odometry.display();

        CommandScheduler.getInstance().run();
        TelemetrySubsystem.updateTelemetry();
    }

    @Override
    public void stop() {
        CommandScheduler.getInstance().reset();
    }
}
