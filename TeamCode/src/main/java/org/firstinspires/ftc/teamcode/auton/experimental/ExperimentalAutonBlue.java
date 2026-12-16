package org.firstinspires.ftc.teamcode.auton.experimental;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.roadrunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubSystem;
import org.firstinspires.ftc.teamcode.subsystems.Outtake;

// EXPERIMENTAL, not tested on a robot yet, dont use at competition
// BLUE auton: start on the back wall facing our cell -> aim w limelight -> shoot 3 -> park in loading zone
// the up cell starts w 3 nectar, so 3 pollen going in should tip it (20) + leave (3) + park (5)
//
// field coords (inches): origin = field center, +x = toward blue alliance wall,
// +y = toward the back wall (away from audience). blue side is x > 0, dont cross x = 0 in auto (G402)
// worked out from the game manual, good to about an inch, measure on a real field
@Autonomous(name = "EXPERIMENTAL Auton Blue", group = "Experimental")
public class ExperimentalAutonBlue extends LinearOpMode {
    // back wall, lined up w the blue hive, shooter (front) facing the cell. assumes an 18in robot
    static final Pose2d START = new Pose2d(12.75, 61.5, Math.toRadians(-90));
    // gets us past the hive frame before driving down the field
    static final Vector2d AROUND_HIVE = new Vector2d(46, 45);
    static final Vector2d NEXT_TO_PARK = new Vector2d(46, -36);
    // loading zone is x 60 to 71, y -47 to -24. only 11in deep so we sit partly in it, which counts
    static final Vector2d PARK = new Vector2d(59, -36);

    static final double TAG_TIMEOUT = 1.0;      // how long to look for the tags before shooting anyway
    static final double AIM_DEADBAND = 1.5;     // degrees, close enough
    static final double MAX_AIM = 20;           // degrees, we start facing the cell so more than this is a bad read
    static final double SHOOTER_OFFSET_LEFT = 5.5; // in, flywheel is this far LEFT of the robot center (from CAD). 0 = aim the robot center
    static final double SPINUP_TIMEOUT = 3.0;   // shoot anyway if the flywheel isnt ready by then
    static final double FEED_SECONDS = 0.4;     // servo time to feed ONE ball, tune this
    static final double SHOT_GAP = 0.5;         // lets the flywheel slow down from a shot before we check its ready again

    private final Outtake outTake = new Outtake();
    private final LimelightSubSystem limelight = new LimelightSubSystem();
    private boolean flywheelOn = true;

    @Override
    public void runOpMode() throws InterruptedException {
        MecanumDrive drive = new MecanumDrive(hardwareMap, START);
        outTake.HardwareMapSubsystem(hardwareMap);
        limelight.HardwareMapSubsystem(hardwareMap);
        limelight.startLimelight();
        limelight.switchPipeline("blue");
        double volt = hardwareMap.voltageSensor.iterator().next().getVoltage();

        while (opModeInInit()) {
            telemetry.addLine("EXPERIMENTAL blue auton, back wall facing the blue cell");
            telemetry.addData("Aim error (deg)", seesTag() ? String.format("%.1f", limelight.getAngleToClusterDeg()) : "NO TAG");
            if (MecanumDrive.PARAMS.kV == 0) telemetry.addLine("ROADRUNNER NOT TUNED, it will shoot but NOT drive");
            telemetry.update();
        }
        if (isStopRequested()) return;

        // keeps the flywheel running every loop until we turn it off
        Action flywheel = p -> {
            if (!flywheelOn) {
                outTake.stop();
                return false;
            }
            // same as teleop: limelight distance picks the flywheel speed (Leo's regression past 40 in).
            // no tag = MIN_VALUE, which is under 40 so it falls back to TARGET_VELOCITY
            outTake.turn_motor(volt, limelight.get3Ddistance());
            return true;
        };

        Actions.runBlocking(new ParallelAction(
                flywheel,
                new SequentialAction(
                        aim(drive),
                        shootOne(),
                        shootOne(),
                        shootOne(),
                        new InstantAction(() -> flywheelOn = false)
                )
        ));
        limelight.turnoffLimeLight();
        if (isStopRequested()) return;

        // built here since aiming changed our heading
        drive.updatePoseEstimate();
        Actions.runBlocking(drive.actionBuilder(drive.localizer.getPose())
                .strafeToLinearHeading(AROUND_HIVE, Math.toRadians(-90))
                .strafeTo(NEXT_TO_PARK)
                .strafeTo(PARK)
                .build());
    }

    private boolean seesTag() {
        return limelight.getAngleToClusterDeg() != Integer.MIN_VALUE;
    }

    // turns to the tags once. no tag or a weird angle = keep the heading we started with
    Action aim(MecanumDrive drive) {
        return new Action() {
            final ElapsedTime timer = new ElapsedTime();
            boolean started = false;
            Action turn = null;

            @Override
            public boolean run(@NonNull TelemetryPacket p) {
                if (!started) {
                    started = true;
                    timer.reset();
                }
                if (turn != null) return turn.run(p);

                double error = limelight.getAngleToClusterDeg();
                if (error == Integer.MIN_VALUE) return timer.seconds() < TAG_TIMEOUT;
                if (Math.abs(error) > MAX_AIM) return false;

                // the limelight lines up the robot CENTER, but the flywheel is off to the left,
                // so turn a little right until the ball's path (not the center) points at the cell
                double dist = limelight.getFloorDistance();
                if (!Double.isNaN(dist) && dist > SHOOTER_OFFSET_LEFT) {
                    error -= Math.toDegrees(Math.asin(SHOOTER_OFFSET_LEFT / dist));
                }
                if (Math.abs(error) <= AIM_DEADBAND) return false;

                // both count left as positive so no sign flip
                drive.updatePoseEstimate();
                turn = drive.actionBuilder(drive.localizer.getPose()).turn(Math.toRadians(error)).build();
                return true;
            }
        };
    }

    // waits for the flywheel, then feeds one ball
    Action shootOne() {
        return new Action() {
            final ElapsedTime timer = new ElapsedTime();
            boolean started = false;
            boolean feeding = false;

            @Override
            public boolean run(@NonNull TelemetryPacket p) {
                if (!started) {
                    started = true;
                    timer.reset();
                }
                if (!feeding) {
                    boolean ready = timer.seconds() > SHOT_GAP && outTake.isReady();
                    if (ready || timer.seconds() > SPINUP_TIMEOUT) {
                        feeding = true;
                        timer.reset();
                        outTake.turnServo();
                    }
                    return true;
                }
                if (timer.seconds() < FEED_SECONDS) return true;
                outTake.offServo();
                return false;
            }
        };
    }
}
