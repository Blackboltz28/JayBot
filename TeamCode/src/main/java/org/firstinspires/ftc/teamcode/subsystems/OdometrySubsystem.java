package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.internal.TelemetrySubsystem;
import org.firstinspires.ftc.teamcode.subsystems.odometry.OpticalFlowSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.odometry.PinpointSubsystem;
import org.firstinspires.ftc.teamcode.util.Constants;
import org.firstinspires.ftc.teamcode.util.control.OdoFilter;
import org.firstinspires.ftc.teamcode.util.types.Pose;

public class OdometrySubsystem extends SubsystemBase {

    private final PinpointSubsystem pinpoint;
    private final OpticalFlowSubsystem otos;
    private Pose position = new Pose(), velocity = new Pose(), acceleration = new Pose();
    private final OdoFilter filterX, filterY, filterH;

    public OdometrySubsystem(HardwareMap map) {
        pinpoint = new PinpointSubsystem(map);
        otos = new OpticalFlowSubsystem(map);

        pinpoint.init(Constants.Odometry.pinpointX, Constants.Odometry.pinpointY);
        otos.init(Constants.Odometry.opticalX, Constants.Odometry.opticalY, Constants.Odometry.opticalH);

        pinpoint.setOffsets(Constants.Odometry.pinpointX, Constants.Odometry.pinpointY);
        otos.setOffsets(Constants.Odometry.opticalX, Constants.Odometry.opticalY, Constants.Odometry.opticalH);

        filterX = new OdoFilter(Constants.Fusion.xBaseAlpha, pinpoint.getPose().x, Constants.Mechanics.maxAcceleration.x);
        filterY = new OdoFilter(Constants.Fusion.yBaseAlpha, pinpoint.getPose().y, Constants.Mechanics.maxAcceleration.y);
        filterH = new OdoFilter(Constants.Fusion.headingBaseAlpha, pinpoint.getPose().heading, Constants.Mechanics.maxAcceleration.heading);
    }

    public void setPosition(Pose pose) {
        otos.setPosition(pose);
        pinpoint.setPosition(pose);

        filterX.setPosition(pose.x);
        filterY.setPosition(pose.y);
        filterH.setPosition(pose.heading);
    }

    public void update() {
        otos.update();
        pinpoint.update();

        Pose pinpointPose = pinpoint.getPose();
        Pose pinpointVel = pinpoint.getVelocity();
        Pose pinpointAccel = pinpoint.getAcceleration();
        Pose otosPose = otos.getPose();
        Pose otosVel = otos.getVelocity();
        Pose otosAccel = otos.getAcceleration();

        position.x = filterX.run(pinpointPose.x, pinpointAccel.x, otosPose.x);
        position.y = filterY.run(pinpointPose.y, pinpointAccel.y, otosPose.y);
        position.heading = AngleUnit.normalizeRadians(filterH.run(pinpointPose.heading, pinpointAccel.heading, otosPose.heading));

//        velocity.x = filterX.run(pinpointVel.x, pinpointAccel.x, otosVel.x);
//        velocity.y = filterY.run(pinpointVel.y, pinpointAccel.y, otosVel.y);
//        velocity.heading = AngleUnit.normalizeRadians(filterH.run(pinpointVel.heading, pinpointAccel.heading, otosVel.heading));
//
//
//        acceleration.x = filterX.run(pinpointAccel.x, pinpointAccel.x, otosAccel.x);
//        acceleration.y = filterY.run(pinpointAccel.y, pinpointAccel.y, otosAccel.y);
//        acceleration.heading = AngleUnit.normalizeRadians(filterH.run(pinpointAccel.heading, pinpointAccel.heading, otosAccel.heading));
    }

    public Pose getPosition() {
        return position;
    }

    public Pose getVelocity() {
        return velocity;
    }

    public Pose fieldToRobotCentric(Pose p) {
        double cos = Math.cos(-position.heading);
        double sin = Math.sin(-position.heading);

        double robotVx = p.x * cos - p.y * sin;
        double robotVy = p.x * sin + p.y * cos;

        return new Pose(robotVx, robotVy, p.heading);
    }

    public Pose getAcceleration() {
        return acceleration;
    }

    public void displaySensorData() {
        TelemetrySubsystem.addLine("*** Optical Flow Data ***");
        TelemetrySubsystem.addData("Position:", otos.getPose());
        TelemetrySubsystem.addData("Velocity:", otos.getVelocity());
        TelemetrySubsystem.addData("Acceleration:", otos.getAcceleration());

        TelemetrySubsystem.addLine("*** Pinpoint Data ***");
        TelemetrySubsystem.addData("Position:", pinpoint.getPose());
        TelemetrySubsystem.addData("Velocity:", pinpoint.getVelocity());
        TelemetrySubsystem.addData("Acceleration:", pinpoint.getAcceleration());

        TelemetrySubsystem.updateTelemetry();
    }

    public void displayPosition() {
        TelemetrySubsystem.addLine("*** Fused Position ***");
        TelemetrySubsystem.addData("Position:", otos.getPose());
        TelemetrySubsystem.updateTelemetry();
    }

    public void display() {
        TelemetrySubsystem.addLine("*** Fused Position ***");
        TelemetrySubsystem.displayRobotOnField(position, 18);
        TelemetrySubsystem.addData("Position:", position);
        TelemetrySubsystem.addData("Velocity:", velocity);
        TelemetrySubsystem.addData("Acceleration:", acceleration);
    }
}
