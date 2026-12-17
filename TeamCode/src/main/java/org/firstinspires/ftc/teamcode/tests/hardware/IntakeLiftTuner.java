package org.firstinspires.ftc.teamcode.tests.hardware;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@Config
@TeleOp(name="Test:IntakeLift")
public class IntakeLiftTuner extends OpMode {
    public static double position = 0.0;
    private Servo servo;

    @Override
    public void init() {
        servo = hardwareMap.get(Servo.class, "lift");
    }

    @Override
    public void loop() {
        servo.setPosition(position);
    }
}
