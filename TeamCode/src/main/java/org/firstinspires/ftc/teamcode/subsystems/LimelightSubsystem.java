package org.firstinspires.ftc.teamcode.subsystems;
import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class LimelightSubsystem extends SubsystemBase {
    private final Limelight3A limelight;
    private final int pollRate = 100;

    private double[] closestPollen, closestNectar;
    private boolean imBlueDaBaDeeDaBaDi;

    public LimelightSubsystem(HardwareMap map){
        try{
            limelight = map.get(Limelight3A.class, "limelight");
            closestPollen = new double[3];
            closestNectar = new double[3];
        }catch(RuntimeException e){
            throw new RuntimeException("Can't find limelight from Hardware Map: " + e);
        }

        limelight.setPollRateHz(100);
        limelight.start();
    }

    public void setPipeline(int p){
        limelight.pipelineSwitch(p);
    }

    public void setTeam(boolean b) {
        // True means blue
        this.imBlueDaBaDeeDaBaDi = b;
    }

    public boolean areWeBlue(){
        return imBlueDaBaDeeDaBaDi;
    }

    public void setClosestPollen(double[] ball) {closestPollen = ball;}

    public double getPollenX() {return closestPollen[0];}
    public double getPollenY() {return closestPollen[1];}
    public double getPollenArea() {return closestPollen[2];}

    public void setClosestNectar(double[] ball){closestNectar = ball;}

    public double getNectarX() {return closestNectar[0];}
    public double getNectarY() {return closestNectar[1];}
    public double getNectarArea() {return closestNectar[2];}
    public LLResult getResult(){
        return limelight.getLatestResult();
    }
}