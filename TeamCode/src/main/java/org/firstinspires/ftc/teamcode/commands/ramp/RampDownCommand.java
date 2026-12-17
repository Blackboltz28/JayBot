package org.firstinspires.ftc.teamcode.commands.ramp;

import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.RampSubsystem;
import org.firstinspires.ftc.teamcode.util.Constants;

public class RampDownCommand extends CommandBase {

    private final RampSubsystem ramp;

    public RampDownCommand(RampSubsystem ramp) {
        this.ramp = ramp;
        addRequirements(ramp);
    }

    @Override
    public void execute() {
        ramp.update(Constants.Ramp.rampDown);
    }
}
