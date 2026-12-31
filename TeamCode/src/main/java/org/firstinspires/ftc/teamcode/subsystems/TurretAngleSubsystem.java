package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.util.Constants;

public class TurretAngleSubsystem extends SubsystemBase {
    private final Servo servo;



    public TurretAngleSubsystem(HardwareMap map) {
        servo = map.get(Servo.class, "hood");
    }

    public void setAngle(double radians) {
        double A = Constants.TurretAngler.servo_x - Constants.TurretAngler.length_hood * Math.cos(radians);
        double B = Constants.TurretAngler.servo_y - Constants.TurretAngler.hood_y - Constants.TurretAngler.length_hood * Math.sin(radians);
        double C = Math.acos((Constants.TurretAngler.length_joint*Constants.TurretAngler.length_joint - A*A - B*B - Constants.TurretAngler.servo_effector*Constants.TurretAngler.servo_effector) / (2*Constants.TurretAngler.servo_effector*Math.sqrt(A*A + B*B)));

        double servo_angle_radians = Math.atan2(B, A) + C;

        servo_angle_radians = Math.max(0.0, Math.min(Math.toRadians(90), servo_angle_radians));

        servo.setPosition(servo_angle_radians);
    }

    public void setPosition(double position) {
        servo.setPosition(position);
    }

    public void setServoAngle(double radians) {
        double position = 0.18 - radians * Math.PI / 4.0 / (0.18 - 0.98);
        setPosition(position);
    }
}
