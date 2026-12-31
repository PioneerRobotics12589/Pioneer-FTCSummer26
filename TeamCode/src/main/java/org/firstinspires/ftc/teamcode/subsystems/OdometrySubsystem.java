package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.commands.odometry.UpdateOdometryCommand;
import org.firstinspires.ftc.teamcode.subsystems.internal.TelemetrySubsystem;
import org.firstinspires.ftc.teamcode.subsystems.odometry.OpticalFlowSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.odometry.PinpointSubsystem;
import org.firstinspires.ftc.teamcode.util.Constants;
import org.firstinspires.ftc.teamcode.util.control.ComplementaryFilter;
import org.firstinspires.ftc.teamcode.util.control.OdoFilter;
import org.firstinspires.ftc.teamcode.util.types.Pose;

public class OdometrySubsystem extends SubsystemBase {

    private final PinpointSubsystem pinpoint;
    private final OpticalFlowSubsystem otos;
    private Pose position = new Pose(), velocity = new Pose(), acceleration = new Pose();
//    private final ComplementaryFilter filter_position, filter_velocity, filter_acceleration;

    public OdometrySubsystem(HardwareMap map) {
        pinpoint = new PinpointSubsystem(map);
        otos = new OpticalFlowSubsystem(map);

        pinpoint.init(Constants.Odometry.pinpointX, Constants.Odometry.pinpointY);
        otos.init(Constants.Odometry.opticalX, Constants.Odometry.opticalY, Constants.Odometry.opticalH);

//        filter_position = new ComplementaryFilter(pinpoint::getPose, otos::getPose, Constants.Fusion.POSITION_GAINS);
//        filter_velocity = new ComplementaryFilter(pinpoint::getVelocity, otos::getVelocity, Constants.Fusion.VELOCITY_GAINS);
//        filter_acceleration = new ComplementaryFilter(pinpoint::getAcceleration, otos::getAcceleration, Constants.Fusion.ACCELERATION_GAINS);
    }

    public void setPosition(Pose pose) {
        otos.setPosition(pose);
        pinpoint.setPosition(pose);

//        filter_position.set(pose);
    }

    public void update() {
        otos.update();
        pinpoint.update();

//        position = filter_position.update();
//        velocity = filter_velocity.update();
//        acceleration = filter_acceleration.update();
        position = pinpoint.getPose().mul(1).add(otos.getPose().mul(0));
    }

    public Pose getPosition() {
        return position;
    }

    public Pose getVelocity() {
        return velocity;
    }

    public Pose fieldToRobotCentric(Pose p) {
        double cos = Math.cos(position.heading);
        double sin = Math.sin(position.heading);

        double robotX = p.x * cos + p.y * sin;
        double robotY = -p.x * sin + p.y * cos;

        return new Pose(robotX, robotY, p.heading);
    }

    public Pose getAcceleration() {
        return acceleration;
    }

    public void displaySensorData() {
        TelemetrySubsystem.addLine("*** Optical Flow Data ***");
        TelemetrySubsystem.addData("Position:", otos.getPose());
        TelemetrySubsystem.addData("Velocity:", otos.getVelocity());
        TelemetrySubsystem.addData("Acceleration:", otos.getAcceleration());

        TelemetrySubsystem.addLine("");

        TelemetrySubsystem.addLine("*** Pinpoint Data ***");
        TelemetrySubsystem.addData("Position", pinpoint.getPose());
        TelemetrySubsystem.addData("Velocity", pinpoint.getVelocity());
        TelemetrySubsystem.addData("Acceleration", pinpoint.getAcceleration());
    }

    public void displayOffsets() {
        // Spin the robot in place 5.5 times
        TelemetrySubsystem.addLine("*** Optical Flow Offsets ***");
        double x = otos.getPose().x, y = otos.getPose().y, heading = 11.0 * Math.PI;
        double sin = Math.sin(heading), cos = Math.cos(heading);
        double offset_otos_x = (x * (cos - 1.0) + y * sin) / (2.0 * (1.0 - cos));
        double offset_otos_y = (-x * sin + y * (cos - 1.0)) / (2.0 * (1.0 - cos));
        TelemetrySubsystem.addData("OTOS X", offset_otos_x);
        TelemetrySubsystem.addData("OTOS Y", offset_otos_y);
        TelemetrySubsystem.addLine("");
        TelemetrySubsystem.addLine("*** Pinpoint Offsets ***");
        double delta_x = pinpoint.getPinpoint().getEncoderX();
        double delta_y = pinpoint.getPinpoint().getEncoderY();
        double offset_pinpoint_x = delta_x / (11.0 * Math.PI * 19.89436789*25.4); // Ticks / (delta_theta * ticks_per_in)
        double offset_pinpoint_y = delta_y / (11.0 * Math.PI * 19.89436789*25.4);
        TelemetrySubsystem.addData("Pinpoint X", offset_pinpoint_x);
        TelemetrySubsystem.addData("Pinpoint Y", offset_pinpoint_y);
    }

    public void display() {
        TelemetrySubsystem.addLine("*** Fused Position ***");
        TelemetrySubsystem.displayRobotOnField(pinpoint.getPose(), 18, "red");
        TelemetrySubsystem.displayRobotOnField(otos.getPose(), 18, "blue");
        TelemetrySubsystem.displayRobotOnField(position, 18, "green");
        TelemetrySubsystem.addData("Position", position);
        TelemetrySubsystem.addData("Velocity", velocity);
        TelemetrySubsystem.addData("Acceleration", acceleration);
    }
}
