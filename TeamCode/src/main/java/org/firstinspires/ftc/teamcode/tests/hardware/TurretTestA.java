package org.firstinspires.ftc.teamcode.tests.hardware;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.commands.odometry.UpdateOdometryCommand;
import org.firstinspires.ftc.teamcode.subsystems.OdometrySubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.internal.TelemetrySubsystem;
import org.firstinspires.ftc.teamcode.util.types.Pose;

@TeleOp(name="Test:TurretTestA")
@Config

public class TurretTestA extends OpMode {
    public static double position = 0.0;
    private OdometrySubsystem odo;
    private TurretSubsystem turret;

    @Override
    public void init(){
        TelemetrySubsystem.init(telemetry);

        turret = new TurretSubsystem((hardwareMap));
        turret.setPositionLocal(0);
        odo = new OdometrySubsystem(hardwareMap);
        odo.setDefaultCommand(new UpdateOdometryCommand(odo));

        odo.setPosition(new Pose(0, 0, 0));

    }
    public void loop(){
        turret.setPositionGlobal(odo,position);
    }
    public void stop(){
    }



}
