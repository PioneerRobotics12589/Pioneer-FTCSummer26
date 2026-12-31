package org.firstinspires.ftc.teamcode.util;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.util.control.Feedforward;
import org.firstinspires.ftc.teamcode.util.control.PID;
import org.firstinspires.ftc.teamcode.util.types.Point;
import org.firstinspires.ftc.teamcode.util.types.Pose;

public class Constants {

    @Config
    public static class Odometry {
        public static double pinpointX = 5.666456691929134, pinpointY = -2.621039369614173;
        public static double opticalX = -2.2107, opticalY = 1.3517, opticalH = 0.0;
    }

    @Config
    public static class Control {
        public static PID velPIDX, velPIDY, velPIDH; // Robot-Relative Velocity PIDs
        public static double pidXkP = 0.075, pidXkI, pidXkD, pidYkP = 0.075, pidYkI, pidYkD, pidHkP = 0.25, pidHkI, pidHkD;
        public static PID pidX = new PID(pidXkP, pidXkI, pidXkD), pidY = new PID(pidYkP, pidYkI, pidYkD), pidH = new PID(pidHkP, pidHkI, pidHkD); // Robot-Relative Position PIDs
        public static Feedforward feedforwardX, feedforwardY, feedforwardH; // Robot-Relative Feedforwards
        public static double bezierResolution = 0.01;
    }

    @Config
    public static class Auto {
        public static double moveSpeed = 0.75;
    }

    @Config
    public static class Fusion {
        public static double gain_pos_x = 0.0, gain_pos_y = 0.0, gain_pos_h = 0.0;
        public static final Pose POSITION_GAINS = new Pose(gain_pos_x, gain_pos_y, gain_pos_h);

        public static double gain_vel_x = 0.0, gain_vel_y = 0.0, gain_vel_h = 0.0;
        public static final Pose VELOCITY_GAINS = new Pose(gain_vel_x, gain_vel_y, gain_vel_h);

        public static double gain_accel_x = 0.0, gain_accel_y = 0.0, gain_accel_h = 0.0;
        public static final Pose ACCELERATION_GAINS = new Pose(gain_accel_x, gain_accel_y, gain_accel_h);
    }

    @Config
    public static class Mechanics {
        public static Pose maxAcceleration;
        public static Pose maxVelocity;
    }

    @Config
    public static class Joysticks {
        public static double expoRate = 0.3;
    }
    @Config
    public static class Ramp {
        public static double rampUp = 0.85;
        public static double rampDown = 0.52;
    }
    @Config
    public static class Umbrella {
        public static double hood = 0.25;
        public static double lowerHood = 0;
    }

    @Config
    public static class IntakeLift {
        public static double liftUp = 0.8;
        public static double liftDown = 0.45;
    }

    @Config
    public static class Flywheel {
        // Quick Start-up PID gains
//        public static double kp_start = 0.0002, ki_start = 0.0, kd_start = 0.00032, kf_start = 0.000421875;
        public static double kp = 200.0, ki = 0, kd = 0, kf = 12.7;
//        public static double kp_on_shoot = 0.00005, ki_on_shoot = 0.0, kd_on_shoot = 0.00032, kf_on_shoot = 0.000421875;
        public static double FILTER_TAU = 0.05;
    }

    @Config
    public static class Swerve {
        public static double frontLeftZeroTic = 0.0,
                frontRightZeroTic = 0.0,
                backLeftZeroTic = 0.0,
                backRightZeroTick = 0.0;

        public static final double encoderTics = 8192.0;
        public static final double gearRatio = 2.5;

        public static double kp = 0.15, ki = 0.0, kd = 0.0; // STEER PID

        // POD POSITIONS RELATIVE TO ROBOT CENTER
        public static double
                flX = -6.0, flY = 8.0,
                frX = 6.0, frY = 8.0,
                blX = -6.0, blY = -8.0,
                brX = 6.0, brY = -8.0;
    }

    @Config
    public static class Hardware {
        public static double transferSpeed = 0.75;
        public static double intakeSpeed = 1.0;
        public static double turretRatio = 255.0/360.0;
    }

    @Config
    public static class Goal {
        public static double leftBlueX = -12, leftBlueY = -12;
        public static Point leftBlue = new Point(-12, 0);
    }

    @Config
    public static class TurretAngler {
        // All distances in mm
        public static double servo_effector = 25.0, length_joint = 145.0, length_hood = 137.5, hood_y = 12.5, servo_x = 90, servo_y = 22.5;
    }
}
