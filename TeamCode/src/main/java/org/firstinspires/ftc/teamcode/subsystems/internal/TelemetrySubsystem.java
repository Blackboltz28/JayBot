package org.firstinspires.ftc.teamcode.subsystems.internal;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.util.types.Pose;

public class TelemetrySubsystem {

    private static Telemetry telemetry;

    private static FtcDashboard dashboard;

    private static TelemetryPacket packet;

    public static void init(Telemetry tele) {
        telemetry = tele;
        dashboard = FtcDashboard.getInstance();
        packet = new TelemetryPacket();
    }

    public static void addLine(String line) {
        packet.addLine(line);
        telemetry.addLine(line);
    }

    public static void addData(String caption, Object value) {
        packet.put(caption, value);
        telemetry.addData(caption, value);
    }

    public static void clear() {
        packet.clearLines();
        telemetry.clear();
    }

    public static void updateTelemetry() {
        dashboard.sendTelemetryPacket(packet);
        packet = new TelemetryPacket();
        telemetry.update();
    }

    public static void displayRobotOnField(Pose robotPose, double SIDE_LENGTH) {
        double[] xs = {(SIDE_LENGTH * Math.cos(robotPose.heading) - SIDE_LENGTH * Math.sin(robotPose.heading)) + robotPose.x,
                (-SIDE_LENGTH * Math.cos(robotPose.heading) - SIDE_LENGTH * Math.sin(robotPose.heading)) + robotPose.x,
                (-SIDE_LENGTH * Math.cos(robotPose.heading) + SIDE_LENGTH * Math.sin(robotPose.heading)) + robotPose.x,
                (SIDE_LENGTH * Math.cos(robotPose.heading) + SIDE_LENGTH * Math.sin(robotPose.heading)) + robotPose.x,
                Math.cos(robotPose.heading) * SIDE_LENGTH + robotPose.x};

        // ys refers to multiple ys
        double[] ys = {(SIDE_LENGTH * Math.sin(robotPose.heading) + SIDE_LENGTH * Math.cos(robotPose.heading)) + robotPose.y,
                (-SIDE_LENGTH * Math.sin(robotPose.heading) + SIDE_LENGTH * Math.cos(robotPose.heading)) + robotPose.y,
                (-SIDE_LENGTH * Math.sin(robotPose.heading) - SIDE_LENGTH * Math.cos(robotPose.heading)) + robotPose.y,
                (SIDE_LENGTH * Math.sin(robotPose.heading) - SIDE_LENGTH * Math.cos(robotPose.heading)) + robotPose.y,
                Math.sin(robotPose.heading) * SIDE_LENGTH + robotPose.y};

        packet.fieldOverlay().fillPolygon(xs, ys).setFill("blue");

        packet.fieldOverlay().setStroke("white");
        packet.fieldOverlay().strokeLine(robotPose.x, robotPose.y, xs[4], ys[4]);
    }
}
