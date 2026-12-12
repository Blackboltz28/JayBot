package org.firstinspires.ftc.teamcode.tests;

import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.commands.drive.MecanumDriveRobotCentricCommand;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.internal.TelemetrySubsystem;

@TeleOp(name="Test:DriveTest")
public class DriveTest extends OpMode {

    @Override
    public void init() {

        CommandScheduler.getInstance().reset();

        TelemetrySubsystem.init(telemetry);

        MecanumDriveSubsystem driveTrain = new MecanumDriveSubsystem(hardwareMap);

        driveTrain.setDefaultCommand(new MecanumDriveRobotCentricCommand(driveTrain,
                () -> gamepad1.left_stick_y,
                () -> -gamepad1.right_stick_x,
                () -> gamepad1.left_stick_x));
    }

    @Override
    public void loop() {
        CommandScheduler.getInstance().run();
    }

    @Override
    public void stop() {
        CommandScheduler.getInstance().reset();
    }
}