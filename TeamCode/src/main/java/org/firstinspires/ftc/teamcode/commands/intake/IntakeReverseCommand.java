package org.firstinspires.ftc.teamcode.commands.intake;

import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;

public class IntakeReverseCommand extends CommandBase {

    private final IntakeSubsystem intake;

    public IntakeReverseCommand(IntakeSubsystem intakeSystem) {
        this.intake = intakeSystem;

        addRequirements(intakeSystem);
    }

    @Override
    public void execute() {
        intake.setPower(-1.0);
    }

    @Override
    public void end(boolean interrupted) {
        intake.setPower(0.0);
    }

}
