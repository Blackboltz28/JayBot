package org.firstinspires.ftc.teamcode.subsystems.odometry;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.util.types.Pose;

public class PinpointSubsystem extends SubsystemBase {

    private final GoBildaPinpointDriver pinpoint;
    private static Pose currentPose;
    private static Pose lastPose;
    private static Pose velocityPose;
    private static Pose prevVel;
    private static Pose accelerationPose;
    private static long lastTime;

    public PinpointSubsystem(HardwareMap map) {
        try {
            pinpoint = map.get(GoBildaPinpointDriver.class, "pinpoint");
        } catch (Exception e) {
            throw new RuntimeException("Cannot find pinpoint hardware map.");
        }
    }

    public void init(double xOffset, double yOffset) {
        pinpoint.setOffsets(xOffset, yOffset, DistanceUnit.INCH);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.REVERSED);
        // ^ Directions or offsets can be a reason why position accumulates
        pinpoint.resetPosAndIMU();
        pinpoint.recalibrateIMU();

        currentPose = new Pose();
        lastPose = new Pose();
        velocityPose = new Pose();
        prevVel = new Pose();
        accelerationPose = new Pose();

        lastTime = System.nanoTime();
    }

    public void setOffsets(double xOffset, double yOffset) {
        pinpoint.setOffsets(xOffset, yOffset, DistanceUnit.INCH);
    }

    public void resetPosition() {
        pinpoint.resetPosAndIMU();
    }

    public void setPosition(Pose newPose) {
        update();
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, newPose.x, newPose.y, AngleUnit.RADIANS, newPose.heading));
        pinpoint.update();
        lastPose = new Pose(newPose);
        update();
    }

    public void update() {
        pinpoint.update();

        long currentTime = System.nanoTime();

        double dt = (currentTime - lastTime) / (1e9);

        currentPose.x = pinpoint.getPosX(DistanceUnit.INCH);
        currentPose.y = pinpoint.getPosY(DistanceUnit.INCH);
        currentPose.heading = pinpoint.getHeading(AngleUnit.RADIANS);

        velocityPose.x = pinpoint.getVelX(DistanceUnit.INCH);
        velocityPose.y = pinpoint.getVelY(DistanceUnit.INCH);
        velocityPose.heading = pinpoint.getHeadingVelocity(AngleUnit.RADIANS.getUnnormalized());

        accelerationPose.x = (velocityPose.x - prevVel.x) / dt;
        accelerationPose.y = (velocityPose.y - prevVel.y) / dt;
        accelerationPose.heading = (velocityPose.heading - prevVel.heading) / dt;

        lastPose = new Pose(currentPose);
        prevVel = new Pose(velocityPose);
        lastTime = currentTime;
    }

    public Pose getPose() {
        return currentPose;
    }

    public Pose getVelocity() {
        return velocityPose;
    }

    public Pose getAcceleration() {
        return accelerationPose;
    }

    public long getLastUpdateNano() {
        return lastTime;
    }
}