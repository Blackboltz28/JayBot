package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.subsystems.gamepad.JoystickSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.internal.TelemetrySubsystem;

public class GamepadSubsystem extends SubsystemBase {
    private Gamepad gamepad;
    private JoystickSubsystem leftX, leftY, rightX, rightY;
    private float rightTrigger;
    // Drive joysticks

    public GamepadSubsystem(Gamepad gamepad) {
        this.gamepad = gamepad;
        // Strafe & Turn Joystick Inversion
        leftX.setInverted(true);
        rightX.setInverted(true);

        leftX = new JoystickSubsystem(() -> gamepad.left_stick_x, 0.0);
        leftY = new JoystickSubsystem(() -> gamepad.left_stick_y, 0.0);
        rightX = new JoystickSubsystem(() -> gamepad.right_stick_x, 0.0);
        rightY = new JoystickSubsystem(() -> gamepad.right_stick_y, 0.0);
        rightTrigger = gamepad.right_trigger;
    }

    public void setJoystickExpos(double leftxExpo, double leftyExpo, double rightxExpo) {
        leftX.setExpo(leftxExpo);
        leftY.setExpo(leftyExpo);
        rightX.setExpo(rightxExpo);
    }

    public double left_x() {
        return leftX.get();
    }

    public double left_y() {
        return leftY.get();
    }

    public double right_x() {
        return rightX.get();
    }

    public double right_y() {
        return rightY.get();
    }

    public double right_trigger(){ return 0.5 * rightTrigger;}

    public void setColor(double r, double g, double b, int durationMs) {
        gamepad.setLedColor(r, g, b, durationMs);
    }

    public Gamepad getGamepad() {
        return gamepad;
    }

    public void display() {
        TelemetrySubsystem.addLine("Gamepad1:");
        TelemetrySubsystem.addLine("LX=" + round(gamepad.left_stick_x, 2) + " LY=" + round(gamepad.left_stick_y, 2));
        TelemetrySubsystem.addLine("RX=" + round(gamepad.right_stick_x, 2) + " RY=" + round(gamepad.right_stick_y, 2));
    }

    private double round(double val, int places) {
        return Math.round(val * Math.pow(10.0, places)) / Math.pow(10.0, places);
    }
}
