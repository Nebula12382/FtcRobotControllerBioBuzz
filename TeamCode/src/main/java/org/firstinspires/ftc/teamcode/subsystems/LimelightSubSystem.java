package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

public class LimelightSubSystem {
    private Limelight3A limelight;


    public void HardwareMapSubsystem(HardwareMap hardwareMap){
        limelight = hardwareMap.get(Limelight3A.class,"limelight");
    }


    public void startLimelight(){
        limelight.setPollRateHz(100);
        limelight.start();
    }

    public void switchPipeline(String color){
        if (color.equals("red")){
            limelight.pipelineSwitch(0);
        }
        else if (color.equals("blue")){
            limelight.pipelineSwitch(1);
        }
    }

    //robot pose from the tags, null when nothing is seen
    private Pose3D botpose() {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            return null;
        }
        return result.getBotpose();
    }

    //floor distance to the tag cluster center (field origin in the .fmap), in inches. NaN = no tag
    //this is the one the shot physics wants, height is handled separately
    public double getFloorDistance() {
        Pose3D botpose = botpose();
        if (botpose == null) {
            return Double.NaN;
        }
        return Math.hypot(botpose.getPosition().x, botpose.getPosition().y) * 39.3701;
    }

    public double get3Ddistance() {
        Pose3D botpose = botpose();
        if (botpose == null) {
            return Integer.MIN_VALUE;
        }

        double xMeters = botpose.getPosition().x;
        double yMeters = botpose.getPosition().y;
        double zMeters = botpose.getPosition().z;

        return Math.sqrt(
                xMeters * xMeters + yMeters * yMeters + zMeters * zMeters
        ) * 39.3701;
    }

    public double getAngleToClusterDeg() {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            return Integer.MIN_VALUE;
        }

        Pose3D botpose = result.getBotpose();
        if (botpose == null) {
            return Integer.MIN_VALUE;
        }

        double xMeters = botpose.getPosition().x;
        double yMeters = botpose.getPosition().y;
        double robotYawDeg = botpose.getOrientation().getYaw();

        double angleToOriginDeg = Math.toDegrees(Math.atan2(-yMeters, -xMeters));
        double errorDeg = angleToOriginDeg - robotYawDeg;

        while (errorDeg > 180) errorDeg -= 360;
        while (errorDeg < -180) errorDeg += 360;

        return errorDeg;
    }


    public void turnoffLimeLight(){
        limelight.stop();
    }
}
