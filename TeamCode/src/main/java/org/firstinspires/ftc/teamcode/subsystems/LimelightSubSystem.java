package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

public class LimelightSubSystem {
    private Limelight3A limelight;
    private static final long MAX_STALENESS_MS = 250; // older than this = dont trust it
    private static final long RESEND_SWITCH_MS = 500;  // how often to re-send the pipeline switch if it didnt take
    // flywheel is this far LEFT of the robot center (from CAD), the aim corrects for it
    public static final double SHOOTER_LEFT_OF_CENTER_IN = 5.5;

    private int wantedPipeline = -1; // -1 = never picked one
    private long lastSwitchMs = 0;


    public void HardwareMapSubsystem(HardwareMap hardwareMap){
        limelight = hardwareMap.get(Limelight3A.class,"limelight");
    }


    public void startLimelight(){
        limelight.setPollRateHz(100);
        limelight.start();
    }

    public void switchPipeline(String color){
        if (color.equals("red")){
            wantedPipeline = 0;
        }
        else if (color.equals("blue")){
            wantedPipeline = 1;
        }
        sendSwitch();
    }

    private void sendSwitch() {
        if (wantedPipeline < 0) return;
        limelight.pipelineSwitch(wantedPipeline);
        lastSwitchMs = System.currentTimeMillis();
    }

    //latest result, or null if it's bad or old. getLatestResult keeps handing back the
    //last frame forever if the limelight stops sending, so old frames count as no tag
    private LLResult freshResult() {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid() || result.getStaleness() > MAX_STALENESS_MS) {
            return null;
        }
        // pipelineSwitch is one web request w no retry. if it gets lost the limelight stays on
        // pipeline 0 (red's), so blue would aim at red's tags. keep re-sending til it takes
        if (wantedPipeline >= 0 && result.getPipelineIndex() != wantedPipeline) {
            if (System.currentTimeMillis() - lastSwitchMs > RESEND_SWITCH_MS) sendSwitch();
            return null;
        }
        return result;
    }

    //robot pose from the tags, null when nothing is seen
    private Pose3D botpose() {
        LLResult result = freshResult();
        if (result == null) {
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
        LLResult result = freshResult();
        if (result == null) {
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


    //how many degrees to turn so the SHOOTER (not the robot center) points at the cluster.
    //+ = turn left (counterclockwise). MIN_VALUE = no tag. angle + distance come from the same frame
    public double getShooterAimErrorDeg() {
        Pose3D botpose = botpose();
        if (botpose == null) {
            return Integer.MIN_VALUE;
        }
        double x = botpose.getPosition().x;
        double y = botpose.getPosition().y;
        double errorDeg = Math.toDegrees(Math.atan2(-y, -x)) - botpose.getOrientation().getYaw();
        while (errorDeg > 180) errorDeg -= 360;
        while (errorDeg < -180) errorDeg += 360;

        // flywheel is off to the left, so turn a little right til the ball's path lines up
        double floorIn = Math.hypot(x, y) * 39.3701;
        if (floorIn > SHOOTER_LEFT_OF_CENTER_IN) {
            errorDeg -= Math.toDegrees(Math.asin(SHOOTER_LEFT_OF_CENTER_IN / floorIn));
        }
        return errorDeg;
    }

    //for debugging: which pipeline the limelight is ACTUALLY running + which tag ids it sees
    public String debugInfo() {
        LLResult result = limelight.getLatestResult();
        if (result == null) return "no data from limelight";
        StringBuilder ids = new StringBuilder();
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            ids.append(tag.getFiducialId()).append(' ');
        }
        String wrong = (wantedPipeline >= 0 && result.getPipelineIndex() != wantedPipeline) ? " WRONG, want " + wantedPipeline : "";
        return "pipeline " + result.getPipelineIndex() + wrong + ", tags: " + (ids.length() == 0 ? "none" : ids.toString().trim())
                + (result.isValid() ? "" : " (not valid)") + ", " + result.getStaleness() + "ms old";
    }

    public void turnoffLimeLight(){
        limelight.stop();
    }
}
