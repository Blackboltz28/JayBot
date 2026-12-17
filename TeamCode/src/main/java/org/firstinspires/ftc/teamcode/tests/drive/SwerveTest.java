package org.firstinspires.ftc.teamcode.tests.drive;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.internal.TelemetrySubsystem;

@Config
@TeleOp(name="Test:SwerveTest")
public class SwerveTest extends OpMode {

    DcMotorEx motor;
    AnalogInput encoder;
    public static double zeroTicks = 0.0;
    public static double multiplier = (2.0*Math.PI)/(8192.0 * 2.5);
    CRServo servo;

    @Override
    public void init() {
        motor = hardwareMap.get(DcMotorEx.class, "motor");
        servo = hardwareMap.get(CRServo.class, "servo");

        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        TelemetrySubsystem.init(telemetry);
    }

    @Override
    public void loop() {
        motor.setPower(-gamepad1.left_stick_x);
        servo.setPower(gamepad1.left_stick_y);
        double delta_ticks = motor.getCurrentPosition() - zeroTicks;

        TelemetrySubsystem.addData("Delta Ticks", delta_ticks);
        TelemetrySubsystem.addData("Angle", AngleUnit.normalizeDegrees(Math.toDegrees(delta_ticks*multiplier)));
        TelemetrySubsystem.updateTelemetry();
    }
}
