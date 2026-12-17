package org.firstinspires.ftc.teamcode.tests.hardware;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.RampSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.internal.TelemetrySubsystem;

@Config
@TeleOp(name="HardwareTest:Ramp")
public class RampTest extends OpMode {
    private RampSubsystem ramp;
    public static double pos;
    public static boolean enable;

    @Override
    public void init() {
        TelemetrySubsystem.init(telemetry);
        ramp = new RampSubsystem(hardwareMap);
    }

    @Override
    public void loop() {
        if (enable) {
            ramp.update(pos);
        }
    }
}
