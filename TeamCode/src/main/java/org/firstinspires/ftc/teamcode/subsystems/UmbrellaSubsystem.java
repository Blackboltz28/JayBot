package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class UmbrellaSubsystem extends SubsystemBase {
    private final Servo servo;

    public UmbrellaSubsystem(HardwareMap map){
        try {
            servo = map.get(Servo.class, "umbrella");
        } catch (Exception e){
            throw new RuntimeException("Cannot find umbrella in hardware map.");
        }

    }

    public void setPostion(double postion) {
        servo.setPosition(postion);
    }


}
