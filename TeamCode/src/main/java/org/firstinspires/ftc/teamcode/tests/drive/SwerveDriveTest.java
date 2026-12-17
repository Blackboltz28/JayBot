package org.firstinspires.ftc.teamcode.tests.drive;

import com.arcrobotics.ftclib.command.CommandScheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.drive.SwerveDriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.internal.TelemetrySubsystem;

@TeleOp(name="Test:SwerveDriveTest")
public class SwerveDriveTest extends OpMode {

    SwerveDriveSubsystem driveTrain;

    @Override
    public void init() {

        CommandScheduler.getInstance().reset();

        TelemetrySubsystem.init(telemetry);

        driveTrain = new SwerveDriveSubsystem(hardwareMap);

//        driveTrain.setDefaultCommand(new DriveRobotCentricCommand(driveTrain,
//                () -> gamepad1.left_stick_y,
//                () -> gamepad1.right_stick_x,
//                () -> gamepad1.left_stick_x));
    }

    @Override
    public void loop() {
        CommandScheduler.getInstance().run();
        driveTrain.display();
        TelemetrySubsystem.updateTelemetry();
    }

    @Override
    public void stop() {
        CommandScheduler.getInstance().reset();
    }
}
