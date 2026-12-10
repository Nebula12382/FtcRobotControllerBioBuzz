package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

import java.util.List;

//@TeleOp(name = "Cluster Distance Any ID", group = "Teleop")
public class ClusterDistanceAnyID extends LinearOpMode {

    private Limelight3A limelight;

    @Override
    public void runOpMode() {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0); // Pipeline 0 = BioBuzz .fmap
        limelight.start();

        waitForStart();

        while (opModeIsActive()) {
            LLResult result = limelight.getLatestResult();

            Pose3D botpose = (result != null && result.isValid()) ? result.getBotpose() : null;
            if (botpose != null) {
                // 1. Distance from Limelight to the cluster center (0, 0, 0)
                // Works automatically whether 1, 2, 3, or 4 tags are seen
                double xMeters = botpose.getPosition().x;
                double yMeters = botpose.getPosition().y;
                double zMeters = botpose.getPosition().z;

                // 2D floor straight-line distance to cluster center (in inches)
                double flatDistToCenterIn = Math.hypot(xMeters, yMeters) * 39.3701;

                // 3D lens-to-cluster-center straight-line distance (in inches)
                double full3dDistToCenterIn = Math.sqrt(
                        xMeters * xMeters + yMeters * yMeters + zMeters * zMeters
                ) * 39.3701;

                telemetry.addData("2D Straight Dist to Center (in)", "%.2f", flatDistToCenterIn);
                telemetry.addData("3D Straight Dist to Center (in)", "%.2f", full3dDistToCenterIn);

                // 2. Check which specific tag ID(s) are currently seen
                List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
                telemetry.addData("Tags Seen Count", fiducials.size());

                for (LLResultTypes.FiducialResult tag : fiducials) {
                    int id = tag.getFiducialId();
                    double tagOffsetFromCenterIn = getTagOffsetInches(id);

                    // Distance from Limelight directly to that specific seen tag
                    double distToThisTagIn = Math.hypot(
                            xMeters,
                            yMeters - (tagOffsetFromCenterIn * 0.0254)
                    ) * 39.3701;

                    telemetry.addData("Tag " + id + " Offset from Center (in)", "%.2f", tagOffsetFromCenterIn);
                    telemetry.addData("Dist to Tag " + id + " (in)", "%.2f", distToThisTagIn);
                }
            } else {
                telemetry.addData("Vision", "No Tag Seen");
            }
            telemetry.update();
        }
        limelight.stop();
    }

    // Exact physical distance from each tag to the cluster center (between 43 & 44)
    private double getTagOffsetInches(int tagId) {
        switch (tagId) {
            case 42: return -6.50; // Far left (-0.1651 m)
            case 43: return -2.75; // Inner left (-0.06985 m)
            case 44: return  2.75; // Inner right (+0.06985 m)
            case 45: return  6.50; // Far right (+0.1651 m)
            default: return  0.0;
        }
    }
}
