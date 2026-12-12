package org.firstinspires.ftc.teamcode.commands.transfer;

import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

public class TransferRunCommand extends CommandBase {
    private final TransferSubsystem transfer;
    private final BooleanSupplier power;

    public TransferRunCommand(TransferSubsystem transferSubsystem, BooleanSupplier powerSupplier) {
        this.transfer = transferSubsystem;
        this.power = powerSupplier;

        addRequirements(transferSubsystem);
    }

    @Override
    public void execute() {
        if (power.getAsBoolean()) {
            transfer.setPower(1.0);
        } else {
            transfer.setPower(-0.2);
        }
    }

    @Override
    public void end(boolean interrupted) {
        transfer.setPower(0.0);
    }
}
