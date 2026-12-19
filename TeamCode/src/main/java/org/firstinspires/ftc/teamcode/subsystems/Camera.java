package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.List;

public class Camera {
    Limelight3A limelight;
    public Camera(HardwareMap hardwareMap) // CONSTRUCTOR - TO CREATE INSTANCE OF CLASS
    {
    limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
        limelight.setPollRateHz(30);
        limelight.start();
    }
    public boolean apriltag(){      //FUNCTION TO SEE IF CAN FIND APRILTAGS
        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid()){
            List<LLResultTypes.FiducialResult> apriltag = result.getFiducialResults();
            if (apriltag.isEmpty()){
                return false;
            }else{
                return true;
            }
        }
        return false; //    RETURNS FALSE IF NOTHING HAPPENS
    }









}
