package org.firstinspires.ftc.teamcode.autos;

import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.RobotContainer;
import org.firstinspires.ftc.teamcode.commands.auto.MoveTowardsCommand;
import org.firstinspires.ftc.teamcode.commands.ramp.RampUpCommand;
import org.firstinspires.ftc.teamcode.subsystems.internal.TelemetrySubsystem;
import org.firstinspires.ftc.teamcode.util.AutoPoints;
import org.firstinspires.ftc.teamcode.util.Constants;
import org.firstinspires.ftc.teamcode.util.types.Pose;

@Autonomous(name="Auto:TestAuto")
public class TestAuto extends LinearOpMode {
    public static double targetX = 10.0, targetY = 10.0, targetH = Math.toRadians(90);
    public static boolean moveTowards = false;
    private RobotContainer robot;

    @Override
    public void runOpMode() throws InterruptedException {
        CommandScheduler.getInstance().reset();
        robot = new RobotContainer(hardwareMap);
        robot.startOdometry();
        robot.odometry.setPosition(AutoPoints.Blue.start_hive_up);
        robot.odometry.setPosition(AutoPoints.Blue.start_hive_up);
        TelemetrySubsystem.init(telemetry);

        waitForStart();


        CommandScheduler.getInstance().schedule(
                new SequentialCommandGroup(
                        new MoveTowardsCommand(
                                robot.odometry,
                                robot.driveTrain,
                                Constants.Control.pidY,
                                Constants.Control.pidH,
                                Constants.Control.pidX,
                                AutoPoints.Blue.shoot_negative_y
                        )
//                        new MoveTowardsCommand(
//                                robot.odometry,
//                                robot.driveTrain,
//                                Constants.Control.pidY,
//                                Constants.Control.pidH,
//                                Constants.Control.pidX,
//                                AutoPoints.Blue.to_spike
//                        )
                ),
                new RampUpCommand(robot.ramp)
        );


        while (opModeIsActive()) {
            robot.odometry.display();
            CommandScheduler.getInstance().run();
            TelemetrySubsystem.updateTelemetry();
        }
    }
}
