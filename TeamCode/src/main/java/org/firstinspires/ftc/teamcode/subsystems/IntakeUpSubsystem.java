package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.commands.odometry.UpdateOdometryCommand;
import org.firstinspires.ftc.teamcode.subsystems.internal.TelemetrySubsystem;
import org.firstinspires.ftc.teamcode.subsystems.odometry.OpticalFlowSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.odometry.PinpointSubsystem;
import org.firstinspires.ftc.teamcode.util.Constants;
import org.firstinspires.ftc.teamcode.util.control.OdoFilter;
import org.firstinspires.ftc.teamcode.util.types.Pose;
public class IntakeUpSubsystem extends SubsystemBase {
    private Servo servo;

    public IntakeUpSubsystem(HardwareMap map){
        try {servo = map.get(Servo.class, "lift");
        } catch (Exception e) {
            throw new RuntimeException("Cannot find IntakeUp in hardware map.");
        }
    }
    public void setPosition(double postion){
        servo.setPosition(postion);
    }
}
