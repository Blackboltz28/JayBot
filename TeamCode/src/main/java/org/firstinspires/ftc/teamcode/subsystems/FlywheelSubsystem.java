
package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.subsystems.internal.TelemetrySubsystem;
import org.firstinspires.ftc.teamcode.util.Constants;

public class FlywheelSubsystem extends SubsystemBase {

    private final DcMotorEx upper;
    private final DcMotorEx lower;
//    private final VoltageSensor battery;

//    private final PID velocityPID;

    private long lastTime;
    private int lastPosition;

    private double currentVelocity;
    private boolean velocityInitialized = false;

    public static double FILTER_TAU = Constants.Flywheel.FILTER_TAU;

    public FlywheelSubsystem(HardwareMap map, VoltageSensor battery) {

        upper = map.get(DcMotorEx.class, "upper");
        lower = map.get(DcMotorEx.class, "lower");

        upper.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        lower.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        upper.setDirection(DcMotorSimple.Direction.FORWARD);
        lower.setDirection(DcMotorSimple.Direction.REVERSE);

        upper.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT
        );

        lower.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT
        );

//        velocityPID = new PID(
//                Constants.Flywheel.kp_start,
//                Constants.Flywheel.ki_start,
//                Constants.Flywheel.kd_start
//        );

        upper.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(Constants.Flywheel.kp, Constants.Flywheel.ki, Constants.Flywheel.kd, Constants.Flywheel.kf));
        lower.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(Constants.Flywheel.kp, Constants.Flywheel.ki, Constants.Flywheel.kd, Constants.Flywheel.kf));

//        this.battery = battery;

        // Initialize encoder measurement timing.
        lastTime = System.nanoTime();
        lastPosition = upper.getCurrentPosition();
    }

//    public double getPower(double nowVel, double targetVelocity) {
//        FILTER_TAU = Constants.Flywheel.FILTER_TAU;
//
//        double error = targetVelocity - nowVel;
//
//        double power = 0;
//
//        power += Constants.Flywheel.kf_start * targetVelocity;
//
//        velocityPID.updateGains(
//                Constants.Flywheel.kp_start,
//                Constants.Flywheel.ki_start,
//                Constants.Flywheel.kd_start
//        );
//
//        power += velocityPID.run(error);
//
//        return Math.max(0.0, Math.min(1.0, power));
//    }

    public void setVelocity(double targetVelocity) {
        upper.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(Constants.Flywheel.kp, Constants.Flywheel.ki, Constants.Flywheel.kd, Constants.Flywheel.kf));
        lower.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(Constants.Flywheel.kp, Constants.Flywheel.ki, Constants.Flywheel.kd, Constants.Flywheel.kf));

//        double measuredVelocity = getVelocity();
//
//        double power = getPower(
//                measuredVelocity,
//                targetVelocity
//        );
//
//        if (targetVelocity == 0) {
//
//            upper.setPower(0.0);
//            lower.setPower(0.0);
//
//        } else {
//
//            upper.setPower(power);
//            lower.setPower(power);
//        }
        currentVelocity = getVelocity();
        upper.setVelocity(targetVelocity);
        lower.setVelocity(targetVelocity);
    }

    public double getVelocity() {

        long time = System.nanoTime();

        int position = upper.getCurrentPosition();

        double dt = (time - lastTime) * 1e-9;

        // Reject invalid or excessively large intervals.
        if (dt <= 0 || dt > 0.25) {

            lastTime = time;
            lastPosition = position;

            return currentVelocity;
        }

        // Calculate raw encoder velocity.
        double rawVelocity =
                (position - lastPosition) / dt;

        // Exponential filter coefficient.
        double tau = Math.max(0.001, FILTER_TAU);

        double alpha = Math.exp(-dt / tau);

        // Initialize the filter without starting from zero.
        if (!velocityInitialized) {

            currentVelocity = rawVelocity;
            velocityInitialized = true;

        } else {

            currentVelocity =
                    alpha * currentVelocity
                            + (1.0 - alpha) * rawVelocity;
        }

        lastTime = time;
        lastPosition = position;

        return currentVelocity;
    }

    public void display() {

        TelemetrySubsystem.addData(
                "Velocity",
                currentVelocity
        );

        TelemetrySubsystem.addData(
                "Power",
                upper.getPower()
        );

        TelemetrySubsystem.addData(
                "Upper Encoder",
                upper.getCurrentPosition()
        );

        TelemetrySubsystem.addData(
                "Lower Encoder",
                lower.getCurrentPosition()
        );
    }
}
