package org.firstinspires.ftc.teamcode.tests;


import com.arcrobotics.ftclib.command.CommandScheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RobotContainer;
import org.firstinspires.ftc.teamcode.commands.odometry.UpdateOdometryCommand;
import org.firstinspires.ftc.teamcode.subsystems.OdometrySubsystem;
import org.firstinspires.ftc.teamcode.subsystems.internal.TelemetrySubsystem;
import org.firstinspires.ftc.teamcode.util.types.Pose;

@TeleOp(name="Test:LocalizationTest")
public class LocalizationTest extends OpMode {
    private OdometrySubsystem odo;

    private Pose maxVelocity;
    private Pose maxAcceleration;

    @Override
    public void init() {

        CommandScheduler.getInstance().reset();

        TelemetrySubsystem.init(telemetry);

        odo = new OdometrySubsystem(hardwareMap);
        odo.setDefaultCommand(new UpdateOdometryCommand(odo));

        odo.setPosition(new Pose(0, 0, 0));
        maxVelocity = new Pose();
        maxAcceleration = new Pose();
    }

    @Override
    public void loop() {
        CommandScheduler.getInstance().run();
        odo.displaySensorData();
        if (gamepad1.cross) {
            odo.setPosition(new Pose(0, 0, 0));
        }

        maxVelocity = Pose.max(maxVelocity, Pose.abs(odo.getVelocity()));
        maxAcceleration = Pose.max(maxAcceleration, Pose.abs(odo.getAcceleration()));


        TelemetrySubsystem.addLine("");
        TelemetrySubsystem.addData("Max Velocity:",      maxVelocity);
        TelemetrySubsystem.addData("Max Acceleration: ", maxAcceleration);
    }

    @Override
    public void stop() {
        CommandScheduler.getInstance().reset();
    }
}

