package org.firstinspires.ftc.teamcode.auton.experimental;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.roadrunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubSystem;
import org.firstinspires.ftc.teamcode.subsystems.Outtake;

// EXPERIMENTAL, not tested on a robot yet, dont use at competition
// BLUE auton: start on the back wall facing our cell -> aim w limelight -> shoot all 4 -> park in loading zone
// the up cell starts w 3 nectar, so 3 pollen going in should tip it (20) + leave (3) + park (5)
//
// field coords (inches): origin = field center, +x = toward blue alliance wall,
// +y = toward the back wall (away from audience). blue side is x > 0, dont cross x = 0 in auto (G402)
// worked out from the game manual, good to about an inch, measure on a real field
@Autonomous(name = "EXPERIMENTAL Auton Blue", group = "Experimental")
public class ExperimentalAutonBlue extends LinearOpMode {
    // back wall, lined up w the blue hive, shooter (front) facing the cell. assumes an 18in robot
    static final Pose2d START = new Pose2d(12.75, 61.5, Math.toRadians(-90));
    // park: straight forward, then straight to the robot's RIGHT, then stop (team call 2026-12-17).
    // both are relative to where the robot is after shooting, not field points.
    // on an official field the robot's right from this start is red's half, check before an event (G402)
    static final double SCOOT_FORWARD = 17;      // inches forward first, clears the hive
    static final double SLIDE_RIGHT = 42;       // inches right after that

    static final double TAG_TIMEOUT = 1.0;      // how long to look for the tags before shooting anyway
    static final double AIM_DEADBAND = 1.5;     // degrees, close enough
    static final double MAX_AIM = 20;           // degrees, we start facing the cell so more than this is a bad read
    static final double SHOOTER_OFFSET_LEFT = 5.5; // in, flywheel is this far LEFT of the robot center (from CAD). 0 = aim the robot center
    static final double SPINUP_TIMEOUT = 3.0;   // shoot anyway if the flywheel isnt ready by then
    static final double FEED_SECONDS = 0.4;     // servo time to feed ONE ball, tune this
    static final double LAST_FEED_SECONDS = 0.8; // longer for the last ball, it didnt make it out w the normal time
    static final double LAST_BALL_CLEAR = 0.5;  // keep the flywheel on this long after the last feed so it actually launches
    static final double SHOT_GAP = 0.5;         // lets the flywheel slow down from a shot before we check its ready again

    private final Outtake outTake = new Outtake();
    private final LimelightSubSystem limelight = new LimelightSubSystem();
    private boolean flywheelOn = true;
    private double lastDist = Integer.MIN_VALUE; // last good limelight distance, MIN_VALUE = never saw a tag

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
            // keeps the last good distance so a dropped tag mid-shot doesnt switch the speed.
            // never saw a tag = MIN_VALUE, which is under 40 so it falls back to TARGET_VELOCITY
            double d = limelight.get3Ddistance();
            if (d != Integer.MIN_VALUE) lastDist = d;
            outTake.turn_motor(volt, lastDist);
            return true;
        };

        Actions.runBlocking(new ParallelAction(
                flywheel,
                new SequentialAction(
                        aim(drive),
                        shootOne(FEED_SECONDS),
                        shootOne(FEED_SECONDS),
                        shootOne(FEED_SECONDS),
                        shootOne(LAST_FEED_SECONDS), // 4th preload, was left in the robot
                        new SleepAction(LAST_BALL_CLEAR),
                        new InstantAction(() -> flywheelOn = false)
                )
        ));
        limelight.turnoffLimeLight();
        if (isStopRequested()) return;

        // built here since aiming changed our heading
        drive.updatePoseEstimate();
        Pose2d shotPose = drive.localizer.getPose();
        Actions.runBlocking(drive.actionBuilder(shotPose)
                .strafeTo(shotPose.position.plus(shotPose.heading.vec().times(SCOOT_FORWARD)))
                .strafeTo(shotPose.position.plus(shotPose.heading.vec().times(SCOOT_FORWARD))
                        .plus(shotPose.heading.plus(-Math.PI / 2).vec().times(SLIDE_RIGHT)))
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
    Action shootOne(double feedSeconds) {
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
                if (timer.seconds() < feedSeconds) return true;
                outTake.offServo();
                return false;
            }
        };
    }
}
