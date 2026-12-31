package org.firstinspires.ftc.teamcode.tests.hardware;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.TurretAngleSubsystem;

@Config
@TeleOp(name="HardwareTest:HoodAngler")
public class TurretAnglerTest extends OpMode {
    public static double position = 0.0;
    private TurretAngleSubsystem angler;

    // 0 degrees - 0.98
    // 90 degrees - 0.18

    @Override
    public void init() {
        angler = new TurretAngleSubsystem(hardwareMap);
    }

    @Override
    public void loop() {
        angler.setServoAngle(position * Math.PI / 180.0);
    }
}
