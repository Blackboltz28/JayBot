package org.firstinspires.ftc.teamcode.subsystems.drive;

import com.arcrobotics.ftclib.geometry.Vector2d;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.subsystems.internal.TelemetrySubsystem;
import org.firstinspires.ftc.teamcode.util.Constants;

public class SwerveDriveSubsystem extends DriveSubsystemBase {

    private final SwerveModuleSubsystem frontLeft, frontRight, backLeft, backRight;
    public SwerveDriveSubsystem(HardwareMap map) {
        frontLeft = new SwerveModuleSubsystem(
                map.get(DcMotorEx.class, "frontLeft"),
                map.get(CRServo.class, "frontLefts"),
                Constants.Swerve.frontLeftZeroTic
        );

        frontRight = new SwerveModuleSubsystem(
                map.get(DcMotorEx.class, "frontRight"),
                map.get(CRServo.class, "frontRights"),
                Constants.Swerve.frontRightZeroTic
        );

        backLeft = new SwerveModuleSubsystem(
                map.get(DcMotorEx.class, "backLeft"),
                map.get(CRServo.class, "backLefts"),
                Constants.Swerve.backLeftZeroTic
        );

        backRight = new SwerveModuleSubsystem(
                map.get(DcMotorEx.class, "backRight"),
                map.get(CRServo.class, "backRights"),
                Constants.Swerve.backRightZeroTick
        );


        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);
    }

    @Override
    public void drive(double move, double turn, double strafe) {

//        if (Math.sqrt(move*move + turn*turn + strafe*strafe) < 0.05) {
//            frontLeft.stop();
//            frontRight.stop();
//            backLeft.stop();
//            backRight.stop();
//            return;
//        }

        Vector2d frontLeftState = getModuleState(move, turn, strafe, Constants.Swerve.flX, Constants.Swerve.flY);
        Vector2d frontRightState = getModuleState(move, turn, strafe, Constants.Swerve.frX, Constants.Swerve.frY);
        Vector2d backLeftState = getModuleState(move, turn, strafe, Constants.Swerve.blX, Constants.Swerve.blY);
        Vector2d backRightState = getModuleState(move, turn, strafe, Constants.Swerve.brX, Constants.Swerve.brY);

        double maxMagnitude = Math.max(
                Math.max(frontLeftState.magnitude(), frontRightState.magnitude()),
                Math.max(backLeftState.magnitude(), backRightState.magnitude())
        );

        double scale = 1.0 / Math.max(1.0, maxMagnitude);

        // Normalize velocity vectors
//        frontLeft.update(frontLeftState.times(scale));
        frontRight.update(frontRightState.times(scale));
        backLeft.update(backLeftState.times(scale));
//        backRight.update(backRightState.times(scale));
    }

    private Vector2d getModuleState(double move, double turn, double strafe, double x, double y) {
        double xVel = strafe - turn * y;
        double yVel = move + turn * x;

        return new Vector2d(xVel, yVel);
    }

    public void display() {
        TelemetrySubsystem.addLine("*** Swerve Modules ***");
        TelemetrySubsystem.addLine("Front Left: " + frontLeft.toString());
        TelemetrySubsystem.addLine("Front Right:" + frontRight.toString());
        TelemetrySubsystem.addLine("Back Left:  " + backLeft.toString());
        TelemetrySubsystem.addLine("Back Right: " + backRight.toString());
    }
}
