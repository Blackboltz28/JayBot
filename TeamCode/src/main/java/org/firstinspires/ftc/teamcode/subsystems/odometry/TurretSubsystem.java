package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class TurretSubsystem extends SubsystemBase {
    private final Servo leftServo;
    private final Servo rightServo;


    public TurretSubsystem(HardwareMap map) {
        try {
            leftServo = map.get(Servo.class, "left");
            rightServo = map.get(Servo.class, "right");
        } catch (Exception e) {
            throw new RuntimeException("Cannot find servos in hardware map.");
        }


    }

    public void setPositionLocal(double targetPosition) {
        if (targetPosition <= 180 && targetPosition >= 0) {
            leftServo.setPosition(targetPosition / 180);
            rightServo.setPosition(targetPosition / 180);


        }
        if (targetPosition > 180 && targetPosition <= 360) {
            leftServo.setPosition(targetPosition / 180 - 2);
            rightServo.setPosition(targetPosition / 180 - 2);
        } else {
            return;
        }


    }

    public void setPositionGlobal(OdometrySubsystem odo, double targetPosition) {
        double currentHeading = odo.getPosition().heading;
        double offset = targetPosition - currentHeading;
        double newPose =currentHeading+offset;
        if (newPose>360){
            setPositionLocal(currentHeading+offset-360);

        }

        else if (newPose<0){
            setPositionLocal(currentHeading+offset+360);

        }
        else{
            setPositionLocal(currentHeading+offset);

        }


    }
}

