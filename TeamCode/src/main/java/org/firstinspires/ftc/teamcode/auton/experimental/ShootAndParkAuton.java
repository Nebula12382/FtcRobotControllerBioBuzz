package org.firstinspires.ftc.teamcode.auton.experimental;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.roadrunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubSystem;
import org.firstinspires.ftc.teamcode.subsystems.Outtake;

// EXPERIMENTAL shoot + park auton, shared by ShootAndParkBlue and ShootAndParkRed
// start on the back wall facing our cell -> drive up a bit -> aim ONCE w limelight -> shoot all 4 at a FIXED speed -> park
// no regression in auton: we always shoot from the same spot, so one tested speed is more consistent than noisy distance reads
// the up cell starts w 3 nectar, so 3 pollen going in should tip it (20) + leave (3) + park (5)
//
// field coords (inches): origin = field center, +x = toward blue alliance wall,
// +y = toward the back wall (away from audience). blue side is x > 0, red side is x < 0 (G402)
// red starts on the other side (x flipped) but drives the same: forward, then the ROBOT's right
// the limelight pipeline picks the tags: "blue" = pipeline 1, "red" = pipeline 0 (LimelightSubSystem)
@Config // AUTON_FLYWHEEL_SPEED can be tuned live on FTC Dashboard (ShootAndParkAuton), resets on robot restart
public abstract class ShootAndParkAuton extends LinearOpMode {
    // THE flywheel speed for all 4 shots (ticks/s). 1086 = 0.97 x 1120, what worked before the regression.
    // shots long = lower it, short = raise it, ~20 at a time
    public static double AUTON_FLYWHEEL_SPEED = 1086;
    // FAR start route (Blue/Red FAR Start): shoots from a new spot, so its own speed. 1086 is a guess, tune it
    public static double FAR_FLYWHEEL_SPEED = 1086;

    // FAR start route: shoot right from the start spot, THEN drive. all robot-relative
    // (red does the same from its own start, field is 180 deg symmetric). 1 tile = 24 in
    static final double FAR_LEFT_IN = 44;          // after shooting: left 2.5 ft + 14 in (team calls 2026-12-18/19)
    static final double FAR_FORWARD_BEFORE_SHOOTING_IN = 2; // scoot forward from the start before shooting
    // FAR shoots from where it's placed, no limelight turn: same heading every run, and blue's limelight
    // setup cant throw it off. place it facing the cell (INIT still shows the aim error to help line it up)
    static final boolean FAR_USE_LIMELIGHT_AIM = false;
    static final double FAR_BETWEEN_SHOTS_SECONDS = 1.3; // FAR: exact time from one ball's feed ending to the next starting
    static final double FAR_FORWARD_IN = 82;       // then 6.5 ft + 4 in forward, then stop
    // after the 4th ball, run the feeder this much longer w the flywheel still on, so nothing is left inside before driving
    static final double FAR_CLEAR_FEED_SECONDS = 1.0;

    // blue start: back wall, lined up w the blue hive, shooter (front) facing the cell. assumes an 18in robot
    static final double START_X_BLUE = 12.75;
    static final double START_Y = 61.5;
    static final double START_HEADING_DEG = -90;

    // all of these are robot-relative, measured from where the robot is, not field points
    static final double DRIVE_UP_BEFORE_SHOOTING_IN = 4;   // forward before aiming + shooting (was 2)
    static final double PARK_FORWARD_IN = 17;              // forward after shooting, clears the hive
    static final double PARK_RIGHT_IN = 45;                // then to the ROBOT's right, same for blue and red (was 42, +3 team call 2026-12-19)

    static final double TAG_WAIT_SECONDS = 1.0;            // how long to look for the tags before shooting anyway
    static final double AIM_GOOD_ENOUGH_DEG = 1.5;         // close enough, dont turn
    static final double AIM_SETTLE_SECONDS = 0.2;          // let the robot stop + the limelight catch up before re-checking the aim
    static final int MAX_AIM_TRIES = 2;                    // turn, re-check, turn again once if still off. only before ball 1
    // one tag alone gives a jumpy position, so auton only turns when at least this many were used.
    // fewer = treated like no tag, it shoots w the heading it was placed at (same every run)
    static final int MIN_TAGS_TO_AIM = 2;
    static final double MAX_AIM_TURN_DEG = 20;             // we start facing the cell so more than this is a bad read
    // FIRST ball only: flywheel has to stay within READY_BAND of its speed for READY_HOLD_SECONDS (it starts from 0).
    // balls 2-4 go on a fixed clock instead (BETWEEN_SHOTS), so every shot gets the exact same recovery time.
    // waiting on the speed for every ball made the gaps random (the wheel wobbles in and out of the band)
    static final double READY_HOLD_SECONDS = 0.3;
    static final double READY_BAND = 30;
    static final double SPINUP_MAX_SECONDS = 3.0;          // first ball: shoot anyway if the wheel still isnt ready by then
    static final double FEED_SECONDS = 0.6;                // servo time to feed ONE ball
    static final double LAST_BALL_FEED_SECONDS = 0.8;      // longer for the last ball, it didnt make it out w the normal time
    static final double AFTER_LAST_SHOT_SECONDS = 0.5;     // keep the flywheel on so the last ball actually launches
    static final double BETWEEN_SHOTS_SECONDS = 1.0;       // close route: exact time from one ball's feed ending to the next starting

    private final String alliance; // "blue" or "red"
    private final boolean farStart; // true = FAR start route, false = the original back-wall route
    private final Outtake outtake = new Outtake();
    private final LimelightSubSystem limelight = new LimelightSubSystem();
    private boolean flywheelOn = true;
    // one line per shot + the aim, shown on the driver hub til the auton ends, to see why a ball missed
    private final java.util.List<String> shotLog = new java.util.ArrayList<>();
    private int ballsShot = 0;

    protected ShootAndParkAuton(String alliance) {
        this(alliance, false);
    }

    protected ShootAndParkAuton(String alliance, boolean farStart) {
        this.alliance = alliance;
        this.farStart = farStart;
    }

    @Override
    public void runOpMode() throws InterruptedException {
        boolean isRed = alliance.equals("red");
        Pose2d start = new Pose2d(isRed ? -START_X_BLUE : START_X_BLUE, START_Y, Math.toRadians(START_HEADING_DEG));

        MecanumDrive drive = new MecanumDrive(hardwareMap, start);
        outtake.HardwareMapSubsystem(hardwareMap);
        // turn_motor w distance 0 uses TARGET_VELOCITY * speedScale, so scale it to our speed.
        // done w speedScale (just this opmode's outtake) so teleop's TARGET_VELOCITY isnt changed
        if (Outtake.TARGET_VELOCITY > 0) outtake.speedScale = flywheelSpeed() / Outtake.TARGET_VELOCITY;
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
            telemetry.addData("Route", farStart ? "FAR start: forward 2, shoot all (no limelight turn), then left 44, forward 82" : "back wall: forward 4, shoot, forward 17, right 45");
            telemetry.addData("Flywheel speed (fixed)", flywheelSpeed());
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
            // distance 0 = under 40, so no regression, just our fixed speed
            outtake.turn_motor(batteryVolts, 0);
            return true;
        };

        Actions.runBlocking(new ParallelAction(
                runFlywheel,
                new SequentialAction(
                        driveToShot(drive, start),
                        // aim once, then hold still and shoot all 4 the same way
                        turnToTags(drive),
                        shootOneBall(drive, FEED_SECONDS),
                        shootOneBall(drive, FEED_SECONDS),
                        shootOneBall(drive, FEED_SECONDS),
                        shootOneBall(drive, LAST_BALL_FEED_SECONDS), // 4th preload
                        clearFeeder(),
                        new SleepAction(AFTER_LAST_SHOT_SECONDS),
                        new InstantAction(() -> flywheelOn = false)
                )
        ));
        limelight.turnoffLimeLight();
        showShotLog();
        if (isStopRequested()) return;

        // built here since aiming changed our heading
        drive.updatePoseEstimate();
        Pose2d shotPose = drive.localizer.getPose();
        Vector2d ahead = shotPose.heading.vec();                    // robot's forward
        Vector2d right = shotPose.heading.plus(-Math.PI / 2).vec(); // robot's right
        if (farStart) {
            Vector2d leftSpot = shotPose.position.plus(right.times(-FAR_LEFT_IN));
            Actions.runBlocking(drive.actionBuilder(shotPose)
                    .strafeTo(leftSpot)
                    .strafeTo(leftSpot.plus(ahead.times(FAR_FORWARD_IN)))
                    .build());
        } else {
            Vector2d forwardSpot = shotPose.position.plus(ahead.times(PARK_FORWARD_IN));
            Actions.runBlocking(drive.actionBuilder(shotPose)
                    .strafeTo(forwardSpot)
                    .strafeTo(forwardSpot.plus(right.times(PARK_RIGHT_IN)))
                    .build());
        }

        // keep the shot log up til the auton ends so we can read it
        while (opModeIsActive()) {
            showShotLog();
            sleep(100);
        }
    }

    // FAR only: feeds again for FAR_CLEAR_FEED_SECONDS so any ball still stuck goes out before we move
    private Action clearFeeder() {
        if (!farStart) return new SleepAction(0);
        return new SequentialAction(
                new InstantAction(outtake::turnServo),
                new SleepAction(FAR_CLEAR_FEED_SECONDS),
                new InstantAction(outtake::offServo));
    }

    private double betweenShots() {
        return farStart ? FAR_BETWEEN_SHOTS_SECONDS : BETWEEN_SHOTS_SECONDS;
    }

    private double flywheelSpeed() {
        return farStart ? FAR_FLYWHEEL_SPEED : AUTON_FLYWHEEL_SPEED;
    }

    // original: 4 in forward before shooting. FAR: 1 in forward
    private Action driveToShot(MecanumDrive drive, Pose2d start) {
        double forward = farStart ? FAR_FORWARD_BEFORE_SHOOTING_IN : DRIVE_UP_BEFORE_SHOOTING_IN;
        return drive.actionBuilder(start)
                .strafeTo(start.position.plus(start.heading.vec().times(forward)))
                .build();
    }

    private void showShotLog() {
        for (String line : shotLog) telemetry.addLine(line);
        telemetry.update();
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
                if (farStart && !FAR_USE_LIMELIGHT_AIM) {
                    if (!started) shotLog.add("aim: off for FAR, shot from the placed heading");
                    started = true;
                    return false;
                }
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
                double aimErrorDeg = limelight.tagsUsedForPosition() >= MIN_TAGS_TO_AIM
                        ? limelight.getShooterAimErrorDeg() : Integer.MIN_VALUE;
                if (aimErrorDeg == Integer.MIN_VALUE) {
                    if (timer.seconds() < AIM_SETTLE_SECONDS + TAG_WAIT_SECONDS) return true;
                    shotLog.add("aim: NO TAG (or under " + MIN_TAGS_TO_AIM + " tags) after " + tries + " turns, shot w the heading it had");
                    return false;
                }
                if (Math.abs(aimErrorDeg) > MAX_AIM_TURN_DEG) {
                    shotLog.add(String.format("aim: error %.1f too big, didnt turn", aimErrorDeg));
                    return false;
                }
                if (Math.abs(aimErrorDeg) <= AIM_GOOD_ENOUGH_DEG || tries >= MAX_AIM_TRIES) {
                    shotLog.add(String.format("aim: done, error %.1f after %d turns", aimErrorDeg, tries));
                    return false;
                }
                tries++;

                // both count left as positive so no sign flip
                drive.updatePoseEstimate();
                turn = drive.actionBuilder(drive.localizer.getPose()).turn(Math.toRadians(aimErrorDeg)).build();
                return true;
            }
        };
    }

    // ball 1: waits til the flywheel has HELD speed. balls 2-4: waits exactly betweenShots(), same every time. then feeds
    Action shootOneBall(MecanumDrive drive, double feedSeconds) {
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
                    boolean ready;
                    boolean go;
                    if (ballsShot == 0) {
                        boolean atSpeed = Math.abs(outtake.getVelocity() - flywheelSpeed()) <= READY_BAND;
                        if (!atSpeed) readyTimer.reset(); // only counts time it's been at speed in a row
                        ready = readyTimer.seconds() > READY_HOLD_SECONDS;
                        go = ready || timer.seconds() > SPINUP_MAX_SECONDS;
                    } else {
                        ready = true; // fixed clock, no speed check
                        go = timer.seconds() > betweenShots();
                    }
                    if (go) {
                        feeding = true;
                        timer.reset();
                        outtake.turnServo();
                        // what the robot looked like the moment this ball fed
                        drive.updatePoseEstimate();
                        double aimNow = limelight.getShooterAimErrorDeg();
                        shotLog.add(String.format("ball %d: wheel %.0f / %.0f%s, heading %.1f, aim err %s",
                                ++ballsShot, outtake.getVelocity(), flywheelSpeed(),
                                ready ? "" : " (TIMED OUT, not ready)",
                                Math.toDegrees(drive.localizer.getPose().heading.toDouble()),
                                aimNow == Integer.MIN_VALUE ? "NO TAG" : String.format("%.1f", aimNow)));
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
