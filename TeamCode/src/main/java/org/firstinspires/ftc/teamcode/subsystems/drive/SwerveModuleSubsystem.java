package org.firstinspires.ftc.teamcode.subsystems.drive;

import static com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.FORWARD;

import androidx.annotation.NonNull;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.arcrobotics.ftclib.geometry.Vector2d;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.util.Constants;
import org.firstinspires.ftc.teamcode.util.control.PID;

public class SwerveModuleSubsystem extends SubsystemBase {

    private final DcMotorEx motor;
    private final CRServo servo;
    private final double zeroTicks;
    private double targetAngle;
    private PID pid;

    public SwerveModuleSubsystem(DcMotorEx motor, CRServo servo, double zeroTic) {
        this.motor = motor;
        this.servo = servo;
        this.zeroTicks = zeroTic;

        this.motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        this.motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER); // Absolute encoder plugged into motor encoder port
        this.motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void update(Vector2d velocity) {
        double motorPower = velocity.magnitude();

        double currentAngle = getAngle();
        targetAngle = Math.atan2(velocity.getY(), velocity.getX());

        double error = AngleUnit.normalizeRadians(
                targetAngle - currentAngle
        );

        if (Math.abs(error) > Math.PI / 2.0) {
            targetAngle = AngleUnit.normalizeRadians(targetAngle + Math.PI);
            motorPower = -motorPower;
            error = AngleUnit.normalizeRadians(targetAngle - currentAngle);
        }

        double servoPower = pid.run(error);

        servo.setPower(servoPower);
//        motor.setPower(motorPower);
    }

    public void stop() {
        motor.setPower(0.0);
        servo.setPower(0.0);
    }

    public void setDirection(DcMotorSimple.Direction direction) {
        motor.setDirection(direction);
        servo.setDirection(direction);

        if (direction == FORWARD) {
            pid = new PID(Constants.Swerve.kp, Constants.Swerve.ki, Constants.Swerve.kd);
        } else {
            pid = new PID(-Constants.Swerve.kp, -Constants.Swerve.ki, -Constants.Swerve.kd);
        }
    }

    public double getAngle() {
        double delta_tics = motor.getCurrentPosition() - zeroTicks; // Read absolute encoder & apply offset
        double multiplier = 2.0 * Math.PI / (Constants.Swerve.encoderTics * Constants.Swerve.gearRatio);
        double theta = delta_tics * multiplier;

        return AngleUnit.normalizeRadians(theta);
    }

    public double getTargetAngle() {
        return targetAngle;
    }

    @NonNull
    @Override
    public String toString() {
        return "Current=" + (Math.round(Math.toDegrees(getAngle())*10.0)/10.0) +
                " Target=" + (Math.round(Math.toDegrees(targetAngle)*10.0)/10.0) +
                " Power=" + (Math.round(motor.getPower()*10.0)/10.0);
    }
}
