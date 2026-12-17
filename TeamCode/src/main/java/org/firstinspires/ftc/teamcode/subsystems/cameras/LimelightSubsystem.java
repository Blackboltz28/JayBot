package org.firstinspires.ftc.teamcode.subsystems.cameras;
import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class LimelightSubsystem extends SubsystemBase {
    private final Limelight3A limelight;
    private final int POLL_RATE = 100;

    private double[] closestPollen, closestNectar;
    private boolean imBlueDaBaDeeDaBaDi;

    public LimelightSubsystem(HardwareMap map){
        try{
            limelight = map.get(Limelight3A.class, "limelight");
            limelight.pipelineSwitch(1);
            closestPollen = new double[3];
            closestNectar = new double[3];
        }catch(RuntimeException e){
            throw new RuntimeException("Can't find limelight from Hardware Map: " + e);
        }

        limelight.setPollRateHz(POLL_RATE);
        limelight.start();
    }
    public void setPipeline(int p){
        limelight.pipelineSwitch(p);
    }

    public void setTeam(boolean b) {
        // True means we are on the blue alliance
        this.imBlueDaBaDeeDaBaDi = b;
    }

    public boolean areWeBlue(){
        return imBlueDaBaDeeDaBaDi;
    }

    //Nectar tx, ty, and estimated area (pixels^2)
    public double[] getClosestNectar()
    {
        if(imBlueDaBaDeeDaBaDi)
            limelight.pipelineSwitch(3);
        else
            limelight.pipelineSwitch(2);

        closestNectar[0] = limelight.getLatestResult().getPythonOutput()[0];
        closestNectar[1] = limelight.getLatestResult().getPythonOutput()[1];
        closestNectar[2] = limelight.getLatestResult().getPythonOutput()[2];

        return closestNectar;
    }

    //Pollen tx, ty, and estimated area (pixels^2)
    public double[] getClosestPollen()
    {
        limelight.pipelineSwitch(1);
        closestPollen[0] = limelight.getLatestResult().getPythonOutput()[0];
        closestPollen[1] = limelight.getLatestResult().getPythonOutput()[1];
        closestPollen[2] = limelight.getLatestResult().getPythonOutput()[2];

        return closestPollen;
    }

    public LLResult getResult(){
        return limelight.getLatestResult();
    }

    //Raw python output for pipeline Limelight is currently on
    public double[] getPythonResult(){return limelight.getLatestResult().getPythonOutput();}
}