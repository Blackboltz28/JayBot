package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.util.types.DriveSpeed;

public class MecanumDriveSubsystem extends SubsystemBase {
    private final DcMotorEx frontLeft, frontRight, backLeft, backRight;
    private Command driveCommand;
    private DriveSpeed speed;

    public MecanumDriveSubsystem(HardwareMap map) {
        try {
            frontLeft = map.get(DcMotorEx.class, "frontLeft");
            frontRight = map.get(DcMotorEx.class, "frontRight");
            backLeft = map.get(DcMotorEx.class, "backLeft");
            backRight = map.get(DcMotorEx.class, "backRight");
        } catch (Exception e) {
            throw new RuntimeException("Cannot find drivetrain motors hardware map.");
        }

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        speed = DriveSpeed.NORMAL;
    }

    private double clamp(double power) {
        return Math.min(1.0, Math.max(power, -1.0));
    }

    public void setSpeed(DriveSpeed speed) {
        this.speed = speed;
    }

    public void drive(double move, double turn, double strafe) {
        double frontLeftPower = (move-turn-strafe);
        double frontRightPower  = (move+turn+strafe);
        double backLeftPower   = (move+turn-strafe);
        double backRightPower  = (move-turn+strafe);

        driveMotors(frontLeftPower, frontRightPower, backLeftPower, backRightPower);
    }

    public void driveMotors(double frontLeftPower, double frontRightPower, double backLeftPower, double backRightPower, boolean enableSpeedControl) {

        double multiplier = 1.0;

        if (enableSpeedControl && this.speed == DriveSpeed.SLOW) {
            multiplier = 0.5;
        }

        // Clamp Powers
        frontLeftPower  = clamp(frontLeftPower * multiplier);
        frontRightPower = clamp(frontRightPower * multiplier);
        backLeftPower   = clamp(backLeftPower * multiplier);
        backRightPower  = clamp(backRightPower * multiplier);

        // Set Drive Motor Powers
        frontLeft.setPower( frontLeftPower);
        frontRight.setPower(frontRightPower);
        backLeft.setPower(  backLeftPower);
        backRight.setPower( backRightPower);
    }

    public void driveMotors(double frontLeftPower, double frontRightPower, double backLeftPower, double backRightPower) {
        // Clamp Powers
        frontLeftPower  = clamp(frontLeftPower);
        frontRightPower = clamp(frontRightPower);
        backLeftPower   = clamp(backLeftPower);
        backRightPower  = clamp(backRightPower);

        // Set Drive Motor Powers
        frontLeft.setPower( frontLeftPower);
        frontRight.setPower(frontRightPower);
        backLeft.setPower(  backLeftPower);
        backRight.setPower( backRightPower);
    }
}