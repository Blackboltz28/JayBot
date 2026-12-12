package org.firstinspires.ftc.teamcode.subsystems;
import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.commands.odometry.UpdateOdometryCommand;
import org.firstinspires.ftc.teamcode.subsystems.internal.TelemetrySubsystem;
import org.firstinspires.ftc.teamcode.subsystems.odometry.OpticalFlowSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.odometry.PinpointSubsystem;
import org.firstinspires.ftc.teamcode.util.Constants;
import org.firstinspires.ftc.teamcode.util.control.OdoFilter;
import org.firstinspires.ftc.teamcode.util.types.Pose;
    //redacted don't use this one - Jayden I
    public class FlyWheelSubSystem extends SubsystemBase {

        private final DcMotorEx motorUpper;
        private final DcMotorEx motorLower;


        public FlyWheelSubSystem(HardwareMap map) {
            try {
                motorUpper = map.get(DcMotorEx.class, "upper");
                motorLower = map.get(DcMotorEx.class, "lower");
            } catch (Exception e) {
                throw new RuntimeException("Cannot find flywheel in hardware map.");
            }
            motorUpper.setDirection(DcMotorSimple.Direction.FORWARD);
            motorLower.setDirection(DcMotorSimple.Direction.REVERSE);
        }


        public void setVelocity(double velocity) {
            motorUpper.setVelocity(velocity);
            motorLower.setVelocity(velocity);

        }
    }
