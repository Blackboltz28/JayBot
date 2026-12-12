package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.subsystems.internal.TelemetrySubsystem;

import java.util.function.DoubleSupplier;

public class FlywheelSubsystem extends SubsystemBase{
    private final DcMotorEx upper;
    private final DcMotorEx lower;

    public FlywheelSubsystem(HardwareMap map) {
        upper = map.get(DcMotorEx.class, "upper");
        lower = map.get(DcMotorEx.class, "lower");

        upper.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        lower.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        upper.setDirection(DcMotorSimple.Direction.REVERSE);

        upper.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        lower.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    public void setVelocity(double velocity) {
        upper.setVelocity(velocity);
        lower.setVelocity(velocity);
    }

    public void display() {
        TelemetrySubsystem.addData("Velocity", (upper.getVelocity() + lower.getVelocity())/2.0);
        TelemetrySubsystem.addData("Upper Encoder", upper.getCurrentPosition());
        TelemetrySubsystem.addData("Lower Encoder", lower.getCurrentPosition());
    }
}
