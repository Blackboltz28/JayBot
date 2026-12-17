package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

//Or are servos wrong? I'm prettry sure its these and not Mihir's motors - Jayden I.
@Config
public class RampSubsystem extends SubsystemBase {
    private final Servo left, right;
    public RampSubsystem(HardwareMap map) {
        left = map.get(Servo.class, "rLeft");
        right = map.get(Servo.class, "rRight");
    }

    public void update(double position) {
        left.setPosition(position);
        right.setPosition(position);
    }

}
