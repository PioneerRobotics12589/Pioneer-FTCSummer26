package org.firstinspires.ftc.teamcode.subsystems;

import android.graphics.Color;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.hardware.ColorRangeSensor;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.subsystems.internal.TelemetrySubsystem;

public class ColorSensorSubsystem extends SubsystemBase {
//    private final RevColorSensorV3 sensor1;
    private final RevColorSensorV3 sensor2;

    public ColorSensorSubsystem(HardwareMap hardwareMap) {
//        sensor1 = hardwareMap.get(RevColorSensorV3.class, "color1");
        sensor2 = hardwareMap.get(RevColorSensorV3.class, "color2");
    }

    public double get1() {
        float[] hsv = {0.0f, 0.0f, 0.0f};
//        Color.colorToHSV(sensor1.getNormalizedColors().toColor(), hsv);
        return hsv[0];
    }

    public double get2() {
        float[] hsv = {0.0f, 0.0f, 0.0f};
        Color.colorToHSV(sensor2.getNormalizedColors().toColor(), hsv);
        return hsv[0];
    }

    public void display() {
        TelemetrySubsystem.addData("Color1", get1());
        TelemetrySubsystem.addData("Color2", get2());
    }
}
