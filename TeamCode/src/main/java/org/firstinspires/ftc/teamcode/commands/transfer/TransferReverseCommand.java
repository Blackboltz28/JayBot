package org.firstinspires.ftc.teamcode.commands.transfer;

import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;

public class TransferReverseCommand extends CommandBase {

    private final TransferSubsystem transfer;

    public TransferReverseCommand(TransferSubsystem transferSubsystem) {
        this.transfer = transferSubsystem;

        addRequirements(transferSubsystem);
    }

    @Override
    public void execute() {
        transfer.setPower(-1.0);
    }
}
