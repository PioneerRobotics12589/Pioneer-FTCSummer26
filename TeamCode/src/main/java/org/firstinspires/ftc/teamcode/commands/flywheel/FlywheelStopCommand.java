package org.firstinspires.ftc.teamcode.commands.flywheel;

import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.FlywheelSubsystem;

import java.util.function.DoubleSupplier;

public class FlywheelStopCommand extends CommandBase {
    private final FlywheelSubsystem flywheel;

    public FlywheelStopCommand(FlywheelSubsystem flywheelSystem) {
        this.flywheel = flywheelSystem;

        addRequirements(flywheelSystem);
    }

    @Override
    public void execute() {
        flywheel.display();
        flywheel.setVelocity(0.0);
    }
}
