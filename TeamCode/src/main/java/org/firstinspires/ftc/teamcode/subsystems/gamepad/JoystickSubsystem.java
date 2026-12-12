package org.firstinspires.ftc.teamcode.subsystems.gamepad;


import com.arcrobotics.ftclib.command.SubsystemBase;

import java.util.function.DoubleSupplier;

public class JoystickSubsystem extends SubsystemBase {
    private final DoubleSupplier supplier;
    private boolean inverted;
    private double expo;

    public JoystickSubsystem(DoubleSupplier joystickSupplier, double expo) {
        supplier = joystickSupplier;
        inverted = false;
        this.expo = expo;
    }

    public void setExpo(double expo) {
        this.expo = expo;
    }

    public void setInverted(boolean inverted) {
        this.inverted = inverted;
    }

    public double get() {
        double value = inverted ? -supplier.getAsDouble() : supplier.getAsDouble();
        return value * (1 - expo) + expo * Math.pow(value, 3);
    }
}

