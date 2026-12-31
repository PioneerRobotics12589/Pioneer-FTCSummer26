package org.firstinspires.ftc.teamcode.subsystems;
import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class LimelightSubsystem extends SubsystemBase {
    private final Limelight3A limelight;
    private final int pollRate = 100;

    public LimelightSubsystem(HardwareMap map){
        try{
            limelight = map.get(Limelight3A.class, "limelight");
        }catch(RuntimeException e){
            throw new RuntimeException("Can't find limelight from Hardware Map: " + e);
        }

        limelight.start();
        limelight.setPollRateHz(100);
    }

    public void setPipeline(int p){
        limelight.pipelineSwitch(p);
    }
    public LLResult getResult(){
        return limelight.getLatestResult();
    }
}