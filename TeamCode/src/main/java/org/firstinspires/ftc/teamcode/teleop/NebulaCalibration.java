package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.subsystems.DriveTrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Outtake;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.Locale;

/**
 * CALIBRATION teleop: find the flywheel RPM that scores at each distance.
 * Uses your existing DriveTrain, Outtake and Intake subsystems unchanged.
 *
 * CONTROLS (gamepad1)
 *   Left stick / right stick X ... drive (left stick click = slow mode, same as NebulaTeleop)
 *   Right trigger / left trigger . intake in / out
 *   A ........................... flywheel on / off
 *   D-pad up / down ............. target RPM +100 / -100
 *   D-pad right / left .......... target RPM +25 / -25
 *   Right bumper ................ shoot (one feed cycle, only when RPM is stable)
 *   Y ........................... record the shot as SCORED
 *   X ........................... record the shot as MISSED
 *   Back ........................ reset the scored/missed tally
 *
 * The numbers are captured the moment you press right bumper, so it doesn't matter if the
 * robot moves before you press Y or X. Each Y/X press logs one row to a CSV.
 * The tally also resets whenever you change the target RPM.
 *
 * NOTE: Limelight SDK method names are written from memory. Check them against the current
 * FTC SDK javadoc before running on the robot.
 */
//@TeleOp(name = "Nebula Calibration", group = "TeleOp")
public class NebulaCalibration extends LinearOpMode {

    // =====================================================================
    //  SET THESE BEFORE USING
    // =====================================================================
    static final String LIMELIGHT_NAME = "limelight"; // name in your robot configuration
    static final int    TARGET_TAG_ID  = 43;          // the one tag you measure from

    static final double CAMERA_PITCH_DEG = 25.0;      // camera tilt UP from level (measure it)

    // Distances YOU measure, in inches, along the shooting direction (horizontal):
    //   shooter->goal = limelight->tag (horizontal) + CAMERA_TO_SHOOTER_IN + TAG_TO_GOAL_IN
    //
    // CAMERA_TO_SHOOTER_IN: + if the shooter exit is FARTHER back from the goal than the
    //                         camera lens; - if the exit is CLOSER to the goal than the lens.
    // TAG_TO_GOAL_IN:       + if the goal opening is FARTHER from the robot than the tag;
    //                       - if the opening is NEARER to the robot than the tag.
    static final double CAMERA_TO_SHOOTER_IN = 0.0;
    static final double TAG_TO_GOAL_IN       = 0.0;

    // RPM here is MOTOR RPM (28 ticks/rev), the same units your Outtake uses.
    static final double TICKS_PER_REV = 28.0;
    static final double START_RPM     = 3200.0;       // ~= Outtake TARGET_VELOCITY 1500 ticks/s
    static final double MAX_RPM       = 4000.0;       // matches Outtake MAX_VELOCITY (1866 ticks/s)

    static final double STABLE_TOL_RPM = 40.0;        // "stable" = within this many RPM of target
    static final double STABLE_TIME_S  = 0.5;         // ...for at least this long, before shooting
    static final double FEED_TIME_S    = 2.0;         // same as NebulaTeleop's servo time
    static final double SLOW_MODE      = 0.15;        // same as NebulaTeleop
    static final long   MAX_STALENESS_MS = 150;       // ignore Limelight data older than this
    static final double SMOOTH_ALPHA   = 0.3;         // distance smoothing (0..1, lower = smoother)

    // If this path fails, the screen will say LOG FAILED. Pick another writable path.
    static final String LOG_PATH = "/sdcard/FIRST/nebula_calibration.csv";
    // =====================================================================

    private static final double IN_PER_M = 39.3701;
    private static final double RECOVERY_TIMEOUT_S = 5.0;

    private final DriveTrain driveTrain = new DriveTrain();
    private final Outtake outTake = new Outtake();
    private final Intake intake = new Intake();
    private final ElapsedTime voltTimer = new ElapsedTime();
    private final ElapsedTime feedTimer = new ElapsedTime();
    private final ElapsedTime stableTimer = new ElapsedTime();

    private DcMotorEx flywheelMotor; // read-only handle to the motor Outtake already controls
    private Limelight3A limelight;

    private boolean outtakeOn = false;
    private double targetRpm = START_RPM;
    private double volt = 12.0;

    private boolean feeding = false;
    private boolean tracking = false;
    private double minRpm = Double.NaN;
    private double recoverySec = Double.NaN;

    private double filtHorizM = Double.NaN;
    private double filtStraightM = Double.NaN;

    private int scored = 0, missed = 0, shotNumber = 0;
    private String lastLog = "(nothing logged yet)";
    private Snap snap = new Snap();

    private boolean lastA, lastUp, lastDown, lastLeft, lastRight, lastY, lastX, lastRb, lastBack;

    /** What the Limelight sees this loop. */
    private static class Vision {
        boolean targetSeen = false;
        int tagCount = 0;
        String visibleIds = "";
        double x = Double.NaN, y = Double.NaN, z = Double.NaN; // camera space, meters
        double tx = Double.NaN, ty = Double.NaN;
        double straightM = Double.NaN, horizM = Double.NaN, upM = Double.NaN;
    }

    /** Everything captured at the moment a shot starts. */
    private static class Snap {
        boolean valid = false;
        int tagCount = 0;
        double horizIn = Double.NaN, straightIn = Double.NaN, goalIn = Double.NaN;
        double tx = Double.NaN, ty = Double.NaN;
        double targetRpm = Double.NaN, actualRpm = Double.NaN, stableS = Double.NaN, volt = Double.NaN;
    }

    @Override
    public void runOpMode() throws InterruptedException {
        driveTrain.HardwareMapSubsystem(hardwareMap);
        outTake.HardwareMapSubsystem(hardwareMap);
        intake.HardwareMapSubsystem(hardwareMap);

        // Same motor object Outtake uses; we only read velocity and power from it.
        flywheelMotor = hardwareMap.get(DcMotorEx.class, "flywheelPollen");

        limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
        limelight.pipelineSwitch(0);
        limelight.start();

        writeHeaderIfNeeded();

        telemetry.addLine("Ready. A = flywheel, D-pad = RPM, RB = shoot, Y/X = scored/missed");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            // ---------- driver inputs (copied from NebulaTeleop) ----------
            double drive = gamepad1.left_stick_y;
            double strafe = gamepad1.left_stick_x;
            double rotation = gamepad1.right_stick_x;

            if (voltTimer.seconds() >= 0.25) {
                volt = driveTrain.GetVolt(hardwareMap);
                voltTimer.reset();
            }

            if (gamepad1.right_trigger > 0.1) {
                intake.in();
            } else if (gamepad1.left_trigger > 0.1) {
                intake.out();
            } else {
                intake.stop();
            }

            // ---------- buttons ----------
            boolean btnA = gamepad1.a;
            boolean btnUp = gamepad1.dpad_up, btnDown = gamepad1.dpad_down;
            boolean btnLeft = gamepad1.dpad_left, btnRight = gamepad1.dpad_right;
            boolean btnY = gamepad1.y, btnX = gamepad1.x;
            boolean btnRb = gamepad1.right_bumper, btnBack = gamepad1.back;

            if (btnA && !lastA) outtakeOn = !outtakeOn;

            double oldRpm = targetRpm;
            if (btnUp && !lastUp)       targetRpm += 100;
            if (btnDown && !lastDown)   targetRpm -= 100;
            if (btnRight && !lastRight) targetRpm += 25;
            if (btnLeft && !lastLeft)   targetRpm -= 25;
            targetRpm = Math.max(0, Math.min(MAX_RPM, targetRpm));
            if (targetRpm != oldRpm) { scored = 0; missed = 0; } // new RPM = new batch
            if (btnBack && !lastBack) { scored = 0; missed = 0; }

            // Outtake's target is TARGET_VELOCITY * speedScale, so this sets the RPM we want.
            // uses the live TARGET_VELOCITY so it stays right when Outtake's value changes
            outTake.speedScale = (targetRpm * TICKS_PER_REV / 60.0) / Math.max(Outtake.TARGET_VELOCITY, 1); // max: target can be dialed to 0 in another opmode

            // ---------- flywheel ----------
            if (outtakeOn) {
                outTake.turn_motor(volt);
            } else {
                outTake.stop();
            }

            double actualRpm = flywheelMotor.getVelocity() * 60.0 / TICKS_PER_REV;
            double rpmError = actualRpm - targetRpm;
            boolean inTol = outtakeOn && Math.abs(rpmError) < STABLE_TOL_RPM;
            if (!inTol) stableTimer.reset();
            double stableFor = inTol ? stableTimer.seconds() : 0.0;

            // ---------- vision ----------
            Vision vis = readVision();
            if (vis.targetSeen) {
                filtHorizM = smooth(filtHorizM, vis.horizM);
                filtStraightM = smooth(filtStraightM, vis.straightM);
            } else {
                filtHorizM = Double.NaN;
                filtStraightM = Double.NaN;
            }
            double horizIn = filtHorizM * IN_PER_M;       // NaN stays NaN
            double straightIn = filtStraightM * IN_PER_M;
            double goalIn = horizIn + CAMERA_TO_SHOOTER_IN + TAG_TO_GOAL_IN;

            // ---------- shooting ----------
            boolean canShoot = outtakeOn && !feeding && outTake.isReady() && stableFor >= STABLE_TIME_S;
            if (btnRb && !lastRb && canShoot) {
                outTake.turnServo();
                feedTimer.reset();
                feeding = true;

                snap = new Snap();
                snap.valid = true;
                snap.tagCount = vis.tagCount;
                snap.horizIn = horizIn;
                snap.straightIn = straightIn;
                snap.goalIn = goalIn;
                snap.tx = vis.tx;
                snap.ty = vis.ty;
                snap.targetRpm = targetRpm;
                snap.actualRpm = actualRpm;
                snap.stableS = stableFor;
                snap.volt = volt;

                tracking = true;
                minRpm = actualRpm;
                recoverySec = Double.NaN;
            }

            if (feeding && feedTimer.seconds() >= FEED_TIME_S) {
                outTake.offServo();
                feeding = false;
            }

            // Track how far the RPM dips and how long it takes to get back in tolerance.
            if (tracking) {
                minRpm = Math.min(minRpm, actualRpm);
                double sinceFeedEnd = feedTimer.seconds() - FEED_TIME_S;
                if (!feeding && inTol) {
                    recoverySec = Math.max(0, sinceFeedEnd);
                    tracking = false;
                } else if (!feeding && sinceFeedEnd > RECOVERY_TIMEOUT_S) {
                    tracking = false; // gave up; recoverySec stays NaN
                }
            }

            // ---------- record results ----------
            if (btnY && !lastY) {
                recordResult(true);
            } else if (btnX && !lastX) {
                recordResult(false);
            }

            // ---------- drive (copied from NebulaTeleop) ----------
            driveTrain.MecanumDriveVoltage(drive, strafe, rotation,
                    gamepad1.left_stick_button ? SLOW_MODE : 1, volt);

            lastA = btnA; lastUp = btnUp; lastDown = btnDown; lastLeft = btnLeft; lastRight = btnRight;
            lastY = btnY; lastX = btnX; lastRb = btnRb; lastBack = btnBack;

            // ---------- telemetry ----------
            String shootStatus;
            if (!outtakeOn) shootStatus = "flywheel OFF (press A)";
            else if (feeding) shootStatus = "FEEDING";
            else if (canShoot) shootStatus = "READY - press right bumper";
            else shootStatus = "waiting for stable RPM";

            int batch = scored + missed;
            String hitRate = batch == 0 ? "--" : String.format(Locale.US, "%.0f%%", 100.0 * scored / batch);

            telemetry.addLine("=== DISTANCE ===");
            telemetry.addData("Shooter -> goal", show(goalIn, 1) + " in  (" + show(goalIn / IN_PER_M, 3) + " m)");
            telemetry.addData("Limelight -> tag (horiz)", show(horizIn, 1) + " in  (" + show(filtHorizM, 3) + " m)");
            telemetry.addData("Limelight -> tag (straight)", show(straightIn, 1) + " in  (" + show(filtStraightM, 3) + " m)");
            telemetry.addData("tx / ty (deg)", show(vis.tx, 2) + " / " + show(vis.ty, 2));
            telemetry.addData("Tag " + TARGET_TAG_ID, vis.targetSeen ? "seen" : "NOT SEEN");
            telemetry.addData("Visible IDs", vis.visibleIds.isEmpty() ? "none" : vis.visibleIds);
            telemetry.addData("Tag above camera (m)", show(vis.upM, 3));

            telemetry.addLine("=== FLYWHEEL ===");
            telemetry.addData("Target RPM", show(targetRpm, 0));
            telemetry.addData("Actual RPM", show(actualRpm, 0));
            telemetry.addData("Error (RPM)", show(rpmError, 0));
            telemetry.addData("Stable (+/-" + (int) STABLE_TOL_RPM + ")",
                    inTol ? "yes, " + show(stableFor, 1) + " s" : "no");
            telemetry.addData("Motor power", show(flywheelMotor.getPower(), 2));
            telemetry.addData("Battery (V)", show(volt, 2));
            telemetry.addData("Shoot", shootStatus);

            telemetry.addLine("=== LAST SHOT ===");
            telemetry.addData("RPM at shot / min",
                    show(snap.valid ? snap.actualRpm : Double.NaN, 0) + " / "
                            + show(snap.valid ? minRpm : Double.NaN, 0));
            telemetry.addData("Dip (RPM)", show(snap.valid ? snap.actualRpm - minRpm : Double.NaN, 0));
            telemetry.addData("Recovery after feed (s)", tracking ? "measuring..." : show(recoverySec, 2));

            telemetry.addLine("=== RESULTS AT THIS RPM ===");
            telemetry.addData("Scored / missed", scored + " / " + missed + "  (" + hitRate + ")");
            telemetry.addData("Total logged", shotNumber);
            telemetry.addData("Last log", lastLog);

            telemetry.addData("Camera xyz (m, debug)",
                    show(vis.x, 3) + ", " + show(vis.y, 3) + ", " + show(vis.z, 3));
            telemetry.update();
        }

        outTake.stop();
        outTake.offServo();
        intake.stop();
        limelight.stop();
    }

    /** Reads the Limelight and computes distances to TARGET_TAG_ID. Never returns null. */
    private Vision readVision() {
        Vision v = new Vision();
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid() || result.getStaleness() > MAX_STALENESS_MS) {
            return v;
        }

        StringBuilder ids = new StringBuilder();
        for (LLResultTypes.FiducialResult f : result.getFiducialResults()) {
            if (ids.length() > 0) ids.append(", ");
            ids.append(f.getFiducialId());
            v.tagCount++;

            if (f.getFiducialId() == TARGET_TAG_ID) {
                // Tag position relative to the camera. Verify units/axes by comparing these
                // numbers with t6t_cs in the Limelight web JSON (x right, y down, z forward).
                Pose3D p = f.getTargetPoseCameraSpace();
                v.x = p.getPosition().toUnit(DistanceUnit.METER).x;
                v.y = p.getPosition().toUnit(DistanceUnit.METER).y;
                v.z = p.getPosition().toUnit(DistanceUnit.METER).z;
                v.tx = f.getTargetXDegrees();
                v.ty = f.getTargetYDegrees();
                v.targetSeen = true;
            }
        }
        v.visibleIds = ids.toString();

        if (v.targetSeen) {
            double pitch = Math.toRadians(CAMERA_PITCH_DEG);
            double forward = v.z * Math.cos(pitch) + v.y * Math.sin(pitch);
            v.horizM = Math.hypot(forward, v.x);
            v.upM = v.z * Math.sin(pitch) - v.y * Math.cos(pitch);
            v.straightM = Math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
        }
        return v;
    }

    /** Logs the shot captured at right-bumper time, with the result you pressed. */
    private void recordResult(boolean didScore) {
        if (!snap.valid) {
            lastLog = "Shoot first (right bumper), then press Y or X";
            return;
        }
        if (didScore) scored++; else missed++;
        shotNumber++;

        String row = String.join(",",
                String.valueOf(shotNumber),
                String.valueOf(System.currentTimeMillis() / 1000L),
                String.valueOf(TARGET_TAG_ID),
                String.valueOf(snap.tagCount),
                csv(snap.horizIn, 2),
                csv(snap.straightIn, 2),
                csv(snap.goalIn, 2),
                csv(snap.tx, 2),
                csv(snap.ty, 2),
                csv(snap.targetRpm, 0),
                csv(snap.actualRpm, 0),
                csv(snap.actualRpm - snap.targetRpm, 0),
                csv(snap.stableS, 2),
                csv(minRpm, 0),
                csv(snap.actualRpm - minRpm, 0),
                csv(recoverySec, 2),
                csv(snap.volt, 2),
                didScore ? "1" : "0");
        appendLine(row);

        lastLog = "#" + shotNumber + (didScore ? " SCORED" : " MISSED")
                + " at " + show(snap.goalIn, 1) + " in, " + show(snap.targetRpm, 0) + " RPM";
    }

    private void writeHeaderIfNeeded() {
        File f = new File(LOG_PATH);
        if (!f.exists()) {
            appendLine("shot,time_unix_s,tag_id,tags_visible,limelight_to_tag_horiz_in,"
                    + "limelight_to_tag_straight_in,shooter_to_goal_in,tx_deg,ty_deg,target_rpm,"
                    + "actual_rpm_at_shot,rpm_error,stable_s,min_rpm_during_feed,dip_rpm,"
                    + "recovery_s,battery_v,scored");
        }
    }

    private void appendLine(String line) {
        try (FileWriter w = new FileWriter(LOG_PATH, true)) {
            w.write(line + "\n");
        } catch (IOException e) {
            lastLog = "LOG FAILED: " + e.getMessage();
        }
    }

    private static double smooth(double prev, double raw) {
        return Double.isNaN(prev) ? raw : SMOOTH_ALPHA * raw + (1 - SMOOTH_ALPHA) * prev;
    }

    /** For the screen: "--" when there is no value. */
    private static String show(double v, int decimals) {
        return Double.isNaN(v) ? "--" : String.format(Locale.US, "%." + decimals + "f", v);
    }

    /** For the CSV: empty cell when there is no value. */
    private static String csv(double v, int decimals) {
        return Double.isNaN(v) ? "" : String.format(Locale.US, "%." + decimals + "f", v);
    }
}