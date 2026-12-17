package org.firstinspires.ftc.teamcode.tests;

import com.arcrobotics.ftclib.command.CommandScheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RobotContainer;
import org.firstinspires.ftc.teamcode.subsystems.internal.TelemetrySubsystem;
import org.firstinspires.ftc.teamcode.util.types.Pose;

@TeleOp(name="Tests:FeedforwardTuner")
public class FeedforwardTuner extends OpMode {

    private RobotContainer robot;

    private int n = 0;

    private double kvma, kama; // Average move FF parameters (in/s/V), (in/s^2/V)
    private double kvsa, kasa; // Average strafe FF parameters (in/s/V), (in/s^2/V)

    @Override
    public void init() {
        CommandScheduler.getInstance().reset();

        robot = new RobotContainer(hardwareMap);

        TelemetrySubsystem.init(telemetry);
        robot.initGamepad(gamepad1);

        robot.startDrive();
        robot.startOdometry();

        // Ensure acceleration computation
        CommandScheduler.getInstance().run();
        CommandScheduler.getInstance().run();
        CommandScheduler.getInstance().run();
    }

    @Override
    public void loop() {
        n++;

        double voltage = robot.battery.getVoltage();

        Pose velR = robot.odometry.fieldToRobotCentric(robot.odometry.getVelocity());
        Pose accR = robot.odometry.fieldToRobotCentric(robot.odometry.getAcceleration());

        if (gamepad1.left_stick_x * voltage != 0 && gamepad1.left_stick_y * voltage != 0) {
            double kvm = Math.abs(velR.y / (gamepad1.left_stick_y * voltage)), kam = Math.abs(accR.y / (gamepad1.left_stick_y * voltage));
            double kvs = Math.abs(velR.x / (-gamepad1.left_stick_x * voltage)), kas = Math.abs(accR.y / (-gamepad1.left_stick_x * voltage));

            // Shift averages
            kvma = (kvma * (n - 1.0) + kvm) / n;
            kama = (kama * (n - 1.0) + kam) / n;

            kvsa = (kvsa * (n - 1.0) + kvs) / n;
            kasa = (kasa * (n - 1.0) + kas) / n;
        }

        TelemetrySubsystem.addLine("*** Feedforward Gains ***");
        TelemetrySubsystem.addData("Move kV", kvma);
        TelemetrySubsystem.addData("Move kA", kama);
        TelemetrySubsystem.addData("Strafe kV", kvsa);
        TelemetrySubsystem.addData("Strafe kA", kvsa);
        TelemetrySubsystem.updateTelemetry();
    }
}
