package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

//Mihir's implementation not sure which one is best...
//wait a second, why DcMotors for something that uses servos... - Jayden I.
public class RampSubSystem extends SubsystemBase {
    private final DcMotorEx ramp;

    public RampSubSystem (HardwareMap map) {
        try {
            ramp = map.get(DcMotorEx.class, "ramp");
        } catch (Exception e) {
            throw new RuntimeException("Cannot find ramp in hardware map.");
        }
        ramp.setDirection(DcMotorSimple.Direction.FORWARD);
    }

    public void setPower(double power) {
        ramp.setPower(power);
    }
}

