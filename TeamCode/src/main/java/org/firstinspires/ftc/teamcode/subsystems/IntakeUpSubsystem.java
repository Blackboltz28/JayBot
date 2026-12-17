package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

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
