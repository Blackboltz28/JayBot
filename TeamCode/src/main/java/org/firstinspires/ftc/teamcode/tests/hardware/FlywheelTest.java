package org.firstinspires.ftc.teamcode.tests.hardware;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@Config
@TeleOp(name="Test:FlywheelTest")
public class FlywheelTest extends OpMode {

    private DcMotorEx flywheel;
    public static double velocity;
    public static double kp = 50.0, ki = 0.0, kd = 0.0;


    @Override
    public void init() {
        flywheel = hardwareMap.get(DcMotorEx.class, "motor");
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    @Override
    public void loop() {
        flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(kp, ki, kd, 0.0f));
        flywheel.setVelocity(velocity);
        telemetry.addData("Velocity", flywheel.getVelocity());
        telemetry.update();
        //I love abgs
    }
}
