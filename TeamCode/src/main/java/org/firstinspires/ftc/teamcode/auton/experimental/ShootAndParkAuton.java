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
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.roadrunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubSystem;
import org.firstinspires.ftc.teamcode.subsystems.Outtake;

// EXPERIMENTAL shoot + park auton, shared by ShootAndParkBlue and ShootAndParkRed
// start on the back wall facing our cell -> drive up a bit -> aim w limelight -> shoot all 4 -> park
// the up cell starts w 3 nectar, so 3 pollen going in should tip it (20) + leave (3) + park (5)
//
// field coords (inches): origin = field center, +x = toward blue alliance wall,
// +y = toward the back wall (away from audience). blue side is x > 0, red side is x < 0 (G402)
// red starts on the other side (x flipped) but drives the same: forward, then the ROBOT's right
// the limelight pipeline picks the tags: "blue" = pipeline 1, "red" = pipeline 0 (LimelightSubSystem)
public abstract class ShootAndParkAuton extends LinearOpMode {
    // blue start: back wall, lined up w the blue hive, shooter (front) facing the cell. assumes an 18in robot
    static final double START_X_BLUE = 12.75;
    static final double START_Y = 61.5;
    static final double START_HEADING_DEG = -90;

    // all of these are robot-relative, measured from where the robot is, not field points
    static final double DRIVE_UP_BEFORE_SHOOTING_IN = 4;   // forward before aiming + shooting (was 2)
    static final double PARK_FORWARD_IN = 17;              // forward after shooting, clears the hive
    static final double PARK_RIGHT_IN = 42;                // then to the ROBOT's right, same for blue and red (team call 2026-12-18)

    static final double TAG_WAIT_SECONDS = 1.0;            // how long to look for the tags before shooting anyway
    static final double AIM_GOOD_ENOUGH_DEG = 1.5;         // close enough, dont turn
    static final double AIM_SETTLE_SECONDS = 0.2;          // let the robot stop + the limelight catch up before re-checking the aim
    static final int MAX_AIM_TRIES = 3;                    // turn, re-check, turn again... up to this many turns per shot
    static final double MAX_AIM_TURN_DEG = 20;             // we start facing the cell so more than this is a bad read
    // (the shooter-left-of-center aim fix lives in LimelightSubSystem now, teleop uses it too)
    static final double READY_HOLD_SECONDS = 0.15;         // flywheel has to STAY at speed this long, not just pass through it
    static final double SPINUP_MAX_SECONDS = 2.0;          // AFTER the between-shots wait, shoot anyway if it still isnt ready
    static final double DISTANCE_SMOOTHING = 0.2;          // 0-1, lower = smoother flywheel target, less jitter from noisy frames
    static final double FEED_SECONDS = 0.6;                // servo time to feed ONE ball
    static final double LAST_BALL_FEED_SECONDS = 0.8;      // longer for the last ball, it didnt make it out w the normal time
    static final double AFTER_LAST_SHOT_SECONDS = 0.5;     // keep the flywheel on so the last ball actually launches
    static final double BETWEEN_SHOTS_SECONDS = 1.2;       // was 0.5, more time between shots so it stays on target

    private final String alliance; // "blue" or "red"
    private final Outtake outtake = new Outtake();
    private final LimelightSubSystem limelight = new LimelightSubSystem();
    private boolean flywheelOn = true;
    private double lastTagDistance = Integer.MIN_VALUE; // last good limelight distance, MIN_VALUE = never saw a tag

    protected ShootAndParkAuton(String alliance) {
        this.alliance = alliance;
    }

    @Override
    public void runOpMode() throws InterruptedException {
        boolean isRed = alliance.equals("red");
        Pose2d start = new Pose2d(isRed ? -START_X_BLUE : START_X_BLUE, START_Y, Math.toRadians(START_HEADING_DEG));

        MecanumDrive drive = new MecanumDrive(hardwareMap, start);
        outtake.HardwareMapSubsystem(hardwareMap);
        limelight.HardwareMapSubsystem(hardwareMap);
        limelight.startLimelight();
        limelight.switchPipeline(alliance);
        double batteryVolts = hardwareMap.voltageSensor.iterator().next().getVoltage();

        while (opModeInInit()) {
            telemetry.addLine("EXPERIMENTAL " + alliance.toUpperCase() + " shoot + park, back wall facing our cell");
            double aim = limelight.getShooterAimErrorDeg();
            telemetry.addData("Aim error (deg)", aim == Integer.MIN_VALUE ? "NO TAG" : String.format("%.1f  (+ = needs to turn left)", aim));
            double dist = limelight.get3Ddistance();
            telemetry.addData("Limelight", limelight.debugInfo()); // blue should say pipeline 1, red pipeline 0
            telemetry.addData("Tag distance (in)", dist == Integer.MIN_VALUE ? "NO TAG" : String.format("%.1f", dist));
            if (MecanumDrive.PARAMS.kV == 0) telemetry.addLine("ROADRUNNER NOT TUNED, it will shoot but NOT drive");
            telemetry.update();
        }
        if (isStopRequested()) return;

        // keeps the flywheel running every loop until we turn it off
        Action runFlywheel = p -> {
            if (!flywheelOn) {
                outtake.stop();
                return false;
            }
            // same as teleop: limelight distance picks the flywheel speed (Leo's regression past 40 in).
            // keeps the last good distance so a dropped tag mid-shot doesnt switch the speed.
            // never saw a tag = MIN_VALUE, which is under 40 so it falls back to TARGET_VELOCITY
            // smoothed so one noisy frame doesnt jump the target speed (and make isReady flicker)
            double distance = limelight.get3Ddistance();
            if (distance != Integer.MIN_VALUE) {
                lastTagDistance = (lastTagDistance == Integer.MIN_VALUE) ? distance
                        : lastTagDistance + DISTANCE_SMOOTHING * (distance - lastTagDistance);
            }
            outtake.turn_motor(batteryVolts, lastTagDistance);
            return true;
        };

        Actions.runBlocking(new ParallelAction(
                runFlywheel,
                new SequentialAction(
                        drive.actionBuilder(start)
                                .strafeTo(start.position.plus(start.heading.vec().times(DRIVE_UP_BEFORE_SHOOTING_IN)))
                                .build(),
                        // re-aim before every ball, a shot can knock the robot off target
                        turnToTags(drive), shootOneBall(FEED_SECONDS),
                        turnToTags(drive), shootOneBall(FEED_SECONDS),
                        turnToTags(drive), shootOneBall(FEED_SECONDS),
                        turnToTags(drive), shootOneBall(LAST_BALL_FEED_SECONDS), // 4th preload
                        new SleepAction(AFTER_LAST_SHOT_SECONDS),
                        new InstantAction(() -> flywheelOn = false)
                )
        ));
        limelight.turnoffLimeLight();
        if (isStopRequested()) return;

        // built here since aiming changed our heading
        drive.updatePoseEstimate();
        Pose2d shotPose = drive.localizer.getPose();
        Pose2d forwardSpot = new Pose2d(shotPose.position.plus(shotPose.heading.vec().times(PARK_FORWARD_IN)), shotPose.heading);
        Actions.runBlocking(drive.actionBuilder(shotPose)
                .strafeTo(forwardSpot.position)
                .strafeTo(forwardSpot.position.plus(shotPose.heading.plus(-Math.PI / 2).vec().times(PARK_RIGHT_IN)))
                .build());
    }

    // turns to the tags, waits, re-checks w the limelight, turns again if still off (up to MAX_AIM_TRIES).
    // no tag or a weird angle = keep the heading we have
    Action turnToTags(MecanumDrive drive) {
        return new Action() {
            final ElapsedTime timer = new ElapsedTime();
            boolean started = false;
            Action turn = null;
            int tries = 0;

            @Override
            public boolean run(@NonNull TelemetryPacket p) {
                if (!started) {
                    started = true;
                    timer.reset();
                }
                if (turn != null) {
                    if (turn.run(p)) return true;
                    turn = null;
                    timer.reset(); // done turning, settle before the next check
                }
                // limelight frames lag a bit, dont trust one from while we were moving
                if (timer.seconds() < AIM_SETTLE_SECONDS) return true;

                // already corrected for the shooter being left of center
                double aimErrorDeg = limelight.getShooterAimErrorDeg();
                if (aimErrorDeg == Integer.MIN_VALUE) return timer.seconds() < AIM_SETTLE_SECONDS + TAG_WAIT_SECONDS;
                if (Math.abs(aimErrorDeg) > MAX_AIM_TURN_DEG) return false;
                if (Math.abs(aimErrorDeg) <= AIM_GOOD_ENOUGH_DEG || tries >= MAX_AIM_TRIES) return false;
                tries++;

                // both count left as positive so no sign flip
                drive.updatePoseEstimate();
                turn = drive.actionBuilder(drive.localizer.getPose()).turn(Math.toRadians(aimErrorDeg)).build();
                return true;
            }
        };
    }

    // waits the between-shots time, then until the flywheel has HELD speed for READY_HOLD_SECONDS, then feeds one ball
    Action shootOneBall(double feedSeconds) {
        return new Action() {
            final ElapsedTime timer = new ElapsedTime();
            final ElapsedTime readyTimer = new ElapsedTime();
            boolean started = false;
            boolean feeding = false;

            @Override
            public boolean run(@NonNull TelemetryPacket p) {
                if (!started) {
                    started = true;
                    timer.reset();
                }
                if (!feeding) {
                    if (!outtake.isReady()) readyTimer.reset(); // only counts time it's been ready in a row
                    boolean ready = timer.seconds() > BETWEEN_SHOTS_SECONDS && readyTimer.seconds() > READY_HOLD_SECONDS;
                    if (ready || timer.seconds() > BETWEEN_SHOTS_SECONDS + SPINUP_MAX_SECONDS) {
                        feeding = true;
                        timer.reset();
                        outtake.turnServo();
                    }
                    return true;
                }
                if (timer.seconds() < feedSeconds) return true;
                outtake.offServo();
                return false;
            }
        };
    }
}
