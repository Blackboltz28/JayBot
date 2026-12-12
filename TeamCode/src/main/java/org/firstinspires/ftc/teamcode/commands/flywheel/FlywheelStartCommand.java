package org.firstinspires.ftc.teamcode.commands.flywheel;


import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.FlywheelSubsystem;

import java.util.function.DoubleSupplier;

public class FlywheelStartCommand extends CommandBase {
    private final FlywheelSubsystem flywheel;
    private final DoubleSupplier vel;

    public FlywheelStartCommand(FlywheelSubsystem flywheelSystem, DoubleSupplier velocitySupplier) {
        this.flywheel = flywheelSystem;
        this.vel = velocitySupplier;

        addRequirements(flywheelSystem);
    }

    @Override
    public void execute() {
        flywheel.setVelocity(vel.getAsDouble());
    }

    @Override
    public void end(boolean interrupted) {
        flywheel.setVelocity(0.0);
    }
}
