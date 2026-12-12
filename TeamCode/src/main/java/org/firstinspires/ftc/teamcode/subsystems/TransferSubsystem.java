package org.firstinspires.ftc.teamcode.subsystems;
import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class TransferSubsystem extends SubsystemBase {

    private final DcMotorEx motor;

    public TransferSubsystem(HardwareMap map) {
        try {
            motor = map.get(DcMotorEx.class, "transfer");
        } catch (Exception e) {
            throw new RuntimeException("Cannot find transfer in hardware map.");
        }
        motor.setDirection(DcMotorSimple.Direction.REVERSE);

    }
    public void setPower(double power) {
        motor.setPower(power);
    }

    }





