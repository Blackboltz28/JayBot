package org.firstinspires.ftc.teamcode.tests.hardware;


import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.internal.TelemetrySubsystem;

@Config
@TeleOp(name="HardwareTest:Transfer")
public class TransferTest extends OpMode {

    private TransferSubsystem intake;

    @Override
    public void init() {
        TelemetrySubsystem.init(telemetry);
        TelemetrySubsystem.addLine("Use Right Trigger to Actuate Intake");
        TelemetrySubsystem.updateTelemetry();
        intake = new TransferSubsystem(hardwareMap);
    }

    @Override
    public void loop() {
        intake.setPower(gamepad1.right_trigger);
//        System.out.prinln("Please work code??????? :)");
    }
}
