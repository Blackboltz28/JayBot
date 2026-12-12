package org.firstinspires.ftc.teamcode.commands.intake;

import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.IntakeUpSubsystem;
import org.firstinspires.ftc.teamcode.util.Constants;

import java.util.function.BooleanSupplier;

public class IntakeLiftCommand extends CommandBase {
    private final IntakeUpSubsystem liftSubsystem;
    private final BooleanSupplier lift;

    public IntakeLiftCommand(IntakeUpSubsystem liftSubsystem, BooleanSupplier lift) {
        this.liftSubsystem = liftSubsystem;
        this.lift = lift;
    }

    @Override
    public void execute() {
        if (lift.getAsBoolean()) {
            liftSubsystem.setPosition(Constants.IntakeLift.liftDown);
        } else {
            liftSubsystem.setPosition(Constants.IntakeLift.liftUp);
        }
    }

    @Override
    public void end(boolean interrupted) {
        liftSubsystem.setPosition(Constants.IntakeLift.liftUp);
    }
}
