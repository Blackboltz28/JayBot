package org.firstinspires.ftc.teamcode.subsystems.drive;

import com.arcrobotics.ftclib.command.SubsystemBase;


// Wrapper class for drive subsystems
// Allows all drive subsystems, as long as they have the drive() function
// Generalized drive subsystems
public abstract class DriveSubsystemBase extends SubsystemBase {
    public void drive(double move, double turn, double strafe) {}
}
