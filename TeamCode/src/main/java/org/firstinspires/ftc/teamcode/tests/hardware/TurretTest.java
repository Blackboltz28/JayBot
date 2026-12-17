package org.firstinspires.ftc.teamcode.tests.hardware;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.subsystems.OdometrySubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.internal.TelemetrySubsystem;

@Config
@TeleOp(name="HardwareTest:TurretTest")
public class TurretTest extends OpMode {

    private TurretSubsystem turret;
    public static double position;

    @Override
    public void init() {
        TelemetrySubsystem.init(telemetry);
        turret = new TurretSubsystem(hardwareMap);
    }

    @Override
    public void loop() {
        turret.setPositionLocal(Math.toRadians(position));
    }
}
