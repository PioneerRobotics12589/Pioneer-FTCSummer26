package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.commands.drive.DriveFieldCentricCommand;
import org.firstinspires.ftc.teamcode.commands.drive.DriveRobotCentricCommand;
import org.firstinspires.ftc.teamcode.commands.flywheel.FlywheelStartCommand;
import org.firstinspires.ftc.teamcode.commands.flywheel.FlywheelStopCommand;
import org.firstinspires.ftc.teamcode.commands.intake.IntakeLiftCommand;
import org.firstinspires.ftc.teamcode.commands.intake.IntakeReverseCommand;
import org.firstinspires.ftc.teamcode.commands.intake.IntakeRunCommand;
import org.firstinspires.ftc.teamcode.commands.odometry.UpdateOdometryCommand;
import org.firstinspires.ftc.teamcode.commands.ramp.RampDownCommand;
import org.firstinspires.ftc.teamcode.commands.ramp.RampUpCommand;
import org.firstinspires.ftc.teamcode.commands.transfer.TransferReverseCommand;
import org.firstinspires.ftc.teamcode.commands.transfer.TransferRunCommand;
import org.firstinspires.ftc.teamcode.commands.turret.TurretTrackCommand;
import org.firstinspires.ftc.teamcode.commands.turret.TurretZeroCommand;
import org.firstinspires.ftc.teamcode.subsystems.ColorSensorSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.GamepadSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeUpSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RampSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.drive.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.OdometrySubsystem;
import org.firstinspires.ftc.teamcode.subsystems.internal.TelemetrySubsystem;
import org.firstinspires.ftc.teamcode.util.Constants;
import org.firstinspires.ftc.teamcode.util.types.Point;
import org.firstinspires.ftc.teamcode.util.types.Pose;

@Config
public class RobotContainer {

    public IntakeSubsystem intake;
    public TransferSubsystem transfer;
    public IntakeUpSubsystem intakeLift;
    public RampSubsystem ramp;
    public FlywheelSubsystem flywheel;
    public TurretSubsystem turret;
    public ColorSensorSubsystem colorSensor;
    public MecanumDriveSubsystem driveTrain;
    public OdometrySubsystem odometry;
    public GamepadSubsystem gamepad1 = null;
    public GamepadSubsystem gamepad2 = null;
    public VoltageSensor battery;

    public static double pollen_velocity = 1200;
    public static double nectar_velocity = 1100;
    public static double velocity = pollen_velocity;
    public static boolean shooting = false;
    public static double lastShotMillis = 0;
    public static boolean flywheelOn = false;
    public static boolean rampDown = false;
    public static boolean turretTracking = false;

    public RobotContainer(HardwareMap map) {
        battery = map.get(VoltageSensor.class, "Control Hub");

        intake = new IntakeSubsystem(map);
        transfer = new TransferSubsystem(map);
//        intakeLift = new IntakeUpSubsystem(map);
        ramp = new RampSubsystem(map);
        driveTrain = new MecanumDriveSubsystem(map);
        odometry = new OdometrySubsystem(map);
        flywheel = new FlywheelSubsystem(map, battery);
        turret = new TurretSubsystem(map);
        colorSensor = new ColorSensorSubsystem(map);
    }

    public void initGamepad(Gamepad gamepad) {
        if (gamepad1 == null) {
            gamepad1 = new GamepadSubsystem(gamepad);

            gamepad1.setJoystickExpos(Constants.Joysticks.expoRate,
                                      Constants.Joysticks.expoRate,
                                      Constants.Joysticks.expoRate);

        } else {
            gamepad2 = new GamepadSubsystem(gamepad);
        }
    }
    public void startOdometry() {
        odometry.setPosition(new Pose(0, 0, 0));
        odometry.setDefaultCommand(new UpdateOdometryCommand(odometry));
    }
    public void startDrive() {
        driveTrain.setDefaultCommand(new DriveFieldCentricCommand(driveTrain,
                                                                         odometry,
                                                                         () -> gamepad1.left_y(),
                                                                         () -> gamepad1.right_x(),
                                                                         () -> gamepad1.left_x()));

//        driveTrain.setDefaultCommand(new DriveRobotCentricCommand(driveTrain,
//                () -> gamepad1.left_y(),
//                () -> gamepad1.right_x(),
//                () -> gamepad1.left_x()));

//        driveTrain.setDefaultCommand(new MecanumDriveVelocityControlRobotCentricCommand(driveTrain,
//                odometry,
//                () -> gamepad1.left_y(),
//                () -> -gamepad1.right_x(),
//                () -> gamepad1.left_x(),
//                Constants.Mechanics.maxVelocity,
//                Constants.Control.feedforwardX,
//                Constants.Control.feedforwardH,
//                Constants.Control.feedforwardY,
//                Constants.Control.velPIDX,
//                Constants.Control.velPIDH,
//                Constants.Control.velPIDY));
    }

    public void startIntakeLift() {
        intakeLift.setDefaultCommand(new IntakeLiftCommand(intakeLift, () -> (gamepad1.getGamepad().left_trigger > 0.0)));
    }

    public void loopIntake() {
        if (gamepad1.getGamepad().left_bumper) {
            CommandScheduler.getInstance().schedule(new IntakeReverseCommand(intake));
        } else {
            CommandScheduler.getInstance().schedule(new IntakeRunCommand(intake, () -> Math.max(gamepad1.getGamepad().left_trigger, gamepad1.getGamepad().right_trigger)));
        }
    }

    public void loopTransfer() {
        if (System.currentTimeMillis() - lastShotMillis > 1000 && shooting) {
            shooting = false;
        } else if (shooting) {
            CommandScheduler.getInstance().schedule(new TransferRunCommand(transfer, () -> gamepad1.getGamepad().right_trigger));
            return;
        }

        if (gamepad1.getGamepad().right_trigger > 0 && flywheel.getVelocity() > velocity - 20 && flywheel.getVelocity() < velocity + 20 && !shooting) {
            shooting = true;
            lastShotMillis = System.currentTimeMillis();
            CommandScheduler.getInstance().schedule(new TransferRunCommand(transfer, () -> gamepad1.getGamepad().right_trigger));
        } else if (gamepad1.getGamepad().left_bumper) {
            CommandScheduler.getInstance().schedule(new TransferReverseCommand(transfer));
        } else if (gamepad1.getGamepad().left_trigger > 0.0) {
            CommandScheduler.getInstance().schedule(new TransferRunCommand(transfer, () -> (0.0)));
        } else {
            CommandScheduler.getInstance().schedule(new TransferRunCommand(transfer, () -> 0));
        }
    }

    public void loopRamp() {
        if (gamepad1.getGamepad().circleWasPressed()) {
            rampDown = !rampDown;
        }

        if (rampDown) {
            CommandScheduler.getInstance().schedule(new RampDownCommand(ramp));
        } else {
            CommandScheduler.getInstance().schedule(new RampUpCommand(ramp));
        }
    }

    public void loopGamepad() {
        if (gamepad1 != null) {
            gamepad1.display();
        }
        TelemetrySubsystem.addLine("");
        if (gamepad2 != null) {
            gamepad2.display();
        }
    }

    public void loopFlywheel() {
        if (gamepad1.getGamepad().triangleWasPressed()) {
            flywheelOn = !flywheelOn;
        }

        double hue1 = colorSensor.get1();
        double hue2 = colorSensor.get2();
        // 180-240 - Blue Nectar
        // 60-180 - Pollen
        // <60 - Red Nectar

//        if (hue1 < 60 && hue2 < 60) {
//            TelemetrySubsystem.addLine("Flywheel Mode: RED NECTAR");
//            velocity = nectar_velocity;
//        } else if (hue1 < 180 && hue2 < 180) {
//            TelemetrySubsystem.addLine("Flywheel Mode: POLLEN");
//            velocity = pollen_velocity;
//        } else {
//            TelemetrySubsystem.addLine("Flywheel Mode: BLUE NECTAR");
//            velocity = nectar_velocity;
//        }

        TelemetrySubsystem.addData("Target Velocity", velocity);

        velocity = 3.48375 * Pose.dist(odometry.getPosition(), Constants.Goal.leftBlue) + 1062.94544;

        if (flywheelOn) {
            CommandScheduler.getInstance().schedule(new FlywheelStartCommand(flywheel, () -> velocity));
        } else {
            CommandScheduler.getInstance().schedule(new FlywheelStopCommand(flywheel));
        }
    }

    public void loopTurret() {
        if (gamepad1.getGamepad().squareWasPressed()) {
            turretTracking = !turretTracking;
        }

        Constants.Goal.leftBlue = new Point(Constants.Goal.leftBlueX, Constants.Goal.leftBlueY);

        if (turretTracking) {
            CommandScheduler.getInstance().schedule(new TurretTrackCommand(turret, odometry));
        } else {
            CommandScheduler.getInstance().schedule(new TurretZeroCommand(turret));
        }
    }
}
