package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.commands.cameras.WebcamRunCommand;
import org.firstinspires.ftc.teamcode.commands.drive.MecanumDriveRobotCentricCommand;
import org.firstinspires.ftc.teamcode.commands.drive.MecanumDriveVelocityControlRobotCentricCommand;
import org.firstinspires.ftc.teamcode.commands.flywheel.FlywheelStartCommand;
import org.firstinspires.ftc.teamcode.commands.intake.IntakeLiftCommand;
import org.firstinspires.ftc.teamcode.commands.intake.IntakeRunCommand;
import org.firstinspires.ftc.teamcode.commands.odometry.UpdateOdometryCommand;
import org.firstinspires.ftc.teamcode.commands.transfer.TransferRunCommand;
import org.firstinspires.ftc.teamcode.subsystems.*;
//import org.firstinspires.ftc.teamcode.subsystems.GamepadSubsystem;
//import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
//import org.firstinspires.ftc.teamcode.subsystems.IntakeUpSubsystem;
//import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
//import org.firstinspires.ftc.teamcode.subsystems.
//import org.firstinspires.ftc.teamcode.subsystems.gamepad.JoystickSubsystem;
//import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem;
//import org.firstinspires.ftc.teamcode.subsystems.OdometrySubsystem;
import org.firstinspires.ftc.teamcode.util.Constants;

@Config
public class RobotContainer {

    public IntakeSubsystem intake;
    public TransferSubsystem transfer;
    public IntakeUpSubsystem intakeLift;
    public FlywheelSubsystem flywheel;
    public TurretSubsystem turret;

    public WebcamSubsystem webcam;
    public MecanumDriveSubsystem driveTrain;
    public OdometrySubsystem odometry;
    public GamepadSubsystem gamepad1;
    public GamepadSubsystem gamepad2;

    public static double velocity;

    public RobotContainer(HardwareMap map) {
        intake = new IntakeSubsystem(map);
        transfer = new TransferSubsystem(map);
        intakeLift = new IntakeUpSubsystem(map);
        driveTrain = new MecanumDriveSubsystem(map);
        odometry = new OdometrySubsystem(map);
        flywheel = new FlywheelSubsystem(map);
        webcam = new WebcamSubsystem(map);
    }

    public void initGamepad(Gamepad gamepad) {
        if (gamepad1 != null) {
            gamepad1 = new GamepadSubsystem(gamepad);

            gamepad1.setJoystickExpos(Constants.Joysticks.expoRate,
                                      Constants.Joysticks.expoRate,
                                      Constants.Joysticks.expoRate);

        } else {
            gamepad2 = new GamepadSubsystem(gamepad);
        }
    }
    public void startOdometry() {
        odometry.setDefaultCommand(new UpdateOdometryCommand(odometry));
    }
    public void startIntake() {
        intake.setDefaultCommand(new IntakeRunCommand(intake, () -> gamepad1.right_trigger()));
    }
    public void startTransfer() {
        transfer.setDefaultCommand(new TransferRunCommand(transfer, () -> gamepad1.getGamepad().right_bumper));
    }

    public void startCamera(){
        webcam.setDefaultCommand(new WebcamRunCommand(webcam));
    }
    public void startDrive() {
        driveTrain.setDefaultCommand(new MecanumDriveRobotCentricCommand(driveTrain,
                                                                         () -> gamepad1.left_y(),
                                                                         () -> -gamepad1.right_x(),
                                                                         () -> gamepad1.left_x()));

//        driveTrain.setDefaultCommand(new MecanumDriveVelocityControlRobotCentricCommand(driveTrain,
//                odometry,
//                () -> gamepad1.left_y(),
//                () -> -gamepad1.right_x(),
//                () -> gamepad1.left_x(),
//                Constants.Mechanics.maxVelocity,
//                Constants.Control.feedforwardX,
//                Constants.Control.feedforwardH,
//                Constants.Control.feedforwardY,
//                Constants.Control.velPIDX,
//                Constants.Control.velPIDH,
//                Constants.Control.velPIDY));
    }
    public void startFlywheel() {
        flywheel.setDefaultCommand(new FlywheelStartCommand(flywheel, () -> velocity));
    }
    public void startIntakeLift() {
        intakeLift.setDefaultCommand(new IntakeLiftCommand(intakeLift, () -> (gamepad1.right_trigger() > 0.1)));
    }
}