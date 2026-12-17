package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.internal.TelemetrySubsystem;
import org.firstinspires.ftc.teamcode.util.types.Point;
import org.firstinspires.ftc.teamcode.util.types.Pose;

public class TurretSubsystem extends SubsystemBase {
    private final Servo turret;


    public TurretSubsystem(HardwareMap map) {
        try {
            turret = map.get(Servo.class, "turret");
        } catch (Exception e) {
            throw new RuntimeException("Cannot find servos in hardware map.");
        }


    }

    public void setPositionLocal(double targetPosition) {
//        if (targetPosition <= 180 && targetPosition > 0) {
//            leftServo.setPosition(targetPosition / 180);
//            rightServo.setPosition(targetPosition / 180);
//
//
//        }
//        if (targetPosition > 180 && targetPosition <= 360) {
//            leftServo.setPosition(targetPosition / 180 - 1);
//            rightServo.setPosition(targetPosition / 180 - 1);
//        } else {
//            return;
//        }

        double angle = AngleUnit.normalizeRadians(targetPosition)*Constants.Hardware.turretRatio + 0.5;
        turret.setPosition(angle);
    }

    public void setPositionGlobal(OdometrySubsystem odo, double targetPosition) {
//        double currentHeading = odo.getPosition().heading;
        Pose currentPosition = odo.getPosition();
        Point goal = Constants.Goal.leftBlue;
//        double offset = targetPosition - currentHeading;
//        double newPose =currentHeading+offset;
//        if (newPose>360){
//            setPositionLocal(currentHeading+offset-360);
//
//        }
//
//        else if (newPose<0){
//            setPositionLocal(currentHeading+offset+360);
//
//        }
//        else {
//            setPositionLocal(currentHeading+offset);
//
//        }

        double angleToGoal = Math.atan2(goal.x - currentPosition.x, goal.y - currentPosition.y);
        double turretAngle = AngleUnit.normalizeRadians(angleToGoal + odo.getPosition().heading);

        TelemetrySubsystem.addData("Turret Target", Math.toDegrees(angleToGoal));
        TelemetrySubsystem.addData("Tracking", goal);
        setPositionLocal(turretAngle);
    }
}


