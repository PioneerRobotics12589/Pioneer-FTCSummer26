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

    public static void displayRobotOnField(Pose robotPose, double SIDE_LENGTH, String color) {
        double r = SIDE_LENGTH / 2.0;
        double cos = Math.cos(robotPose.heading);
        double sin = Math.sin(robotPose.heading);

        // 4 corners of the robot
        double[] xs = {
                (r * cos - r * sin) + robotPose.y,
                (-r * cos - r * sin) + robotPose.y,
                (-r * cos + r * sin) + robotPose.y,
                (r * cos + r * sin) + robotPose.y
        };

        double[] ys = {
                (r * sin + r * cos) + robotPose.x,
                (-r * sin + r * cos) + robotPose.x,
                (-r * sin - r * cos) + robotPose.x,
                (r * sin - r * cos) + robotPose.x
        };

        // Front center point for the heading line
        double frontX = cos * r + robotPose.y;
        double frontY = sin * r + robotPose.x;

        packet.fieldOverlay().setFill(color).fillPolygon(xs, ys);
        packet.fieldOverlay().setStroke("white").strokeLine(robotPose.y, robotPose.x, frontX, frontY);
    }

    public static void displayPoint(Pose pose) {
        // Match displayRobotOnField's swapped (y, x) coordinate system
        packet.fieldOverlay()
                .setFill("red")
                .fillCircle(pose.y, pose.x, 3.0);
    }

    public static void drawLine(Pose pose1, Pose pose2) {
        packet.fieldOverlay()
                .setStroke("green")
                .strokeLine(pose1.y, pose1.x, pose2.y, pose2.x);
    }
}
