package org.firstinspires.ftc.teamcode.commands.auto;

import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.OdometrySubsystem;
import org.firstinspires.ftc.teamcode.subsystems.drive.DriveSubsystemBase;
import org.firstinspires.ftc.teamcode.subsystems.drive.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.internal.TelemetrySubsystem;
import org.firstinspires.ftc.teamcode.util.Constants;
import org.firstinspires.ftc.teamcode.util.control.PID;
import org.firstinspires.ftc.teamcode.util.types.Pose;

public class MoveTowardsCommand extends CommandBase {

    private final OdometrySubsystem odometry;
    private final DriveSubsystemBase drivetrain;
    private PID movePID, turnPID, strafePID;
    private final Pose target;

    public MoveTowardsCommand(OdometrySubsystem odometry,
                              DriveSubsystemBase drivetrain,
                              PID movePID,
                              PID turnPID,
                              PID strafePID,
                              Pose targetPose) {
        this.odometry = odometry;
        this.drivetrain = drivetrain;

        this.movePID = movePID;
        this.strafePID = strafePID;
        this.turnPID = turnPID;

        this.target = targetPose;
    }

    @Override
    public void execute() {
        strafePID = new PID(Constants.Control.pidXkP, Constants.Control.pidXkI, Constants.Control.pidXkD);
        movePID = new PID(Constants.Control.pidYkP, Constants.Control.pidYkI, Constants.Control.pidYkD);
        turnPID = new PID(Constants.Control.pidHkP, Constants.Control.pidHkI, Constants.Control.pidHkD);
        Pose robot = odometry.getPosition();

        Pose delta = target.sub(robot);

        Pose delta_robot_centric = odometry.fieldToRobotCentric(delta);

        double rawError = target.heading - robot.heading;
        double errorHeading = Math.atan2(Math.sin(rawError), Math.cos(rawError));

        double movePower = movePID.run(delta_robot_centric.y);
        double strafePower = strafePID.run(-delta_robot_centric.x);
        double turnPower = turnPID.run(errorHeading);

        drivetrain.drive(-movePower, turnPower, strafePower);

        TelemetrySubsystem.addLine("Move=" + Math.round(movePower*100.0)/100.0 + ", Turn=" + Math.round(turnPower*100.0)/100.0 + ", Strafe=" + Math.round(strafePower*100.0)/100.0);
        TelemetrySubsystem.addLine("dx=" + delta_robot_centric.x + ", dy=" + delta_robot_centric.y + ", dh=" + errorHeading);
        TelemetrySubsystem.drawLine(odometry.getPosition(), target);

        TelemetrySubsystem.updateTelemetry();
    }

    @Override
    public boolean isFinished() {
        return odometry.getPosition().withinRange(target, 2.0, 2.0, Math.toRadians(10.0));
    }
}
