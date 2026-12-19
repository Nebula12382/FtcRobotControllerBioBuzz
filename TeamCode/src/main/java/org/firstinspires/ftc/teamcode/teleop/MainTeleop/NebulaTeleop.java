package org.firstinspires.ftc.teamcode.teleop.MainTeleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.DriveTrain;
import org.firstinspires.ftc.teamcode.subsystems.Flap;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubSystem;
import org.firstinspires.ftc.teamcode.subsystems.Outtake;
import org.firstinspires.ftc.teamcode.subsystems.ShotPhysics;


public abstract class NebulaTeleop extends LinearOpMode {
    private final String allianceColor;
    protected final boolean fieldCentric;
    // true = show the shot physics readouts (SHOT / D-PAD), only the experimental teleops turn this on
    protected final boolean useShotPhysics;

    public NebulaTeleop(String allianceColor) {
        this(allianceColor, true); // Defaults to field-centric
    }

    public NebulaTeleop(String allianceColor, boolean fieldCentric) {
        this(allianceColor, fieldCentric, false);
    }

    public NebulaTeleop(String allianceColor, boolean fieldCentric, boolean useShotPhysics) {
        this.allianceColor = allianceColor;
        this.fieldCentric = fieldCentric;
        this.useShotPhysics = useShotPhysics;
    }

    private final DriveTrain driveTrain = new DriveTrain();
    private final Outtake outTake = new Outtake();
    private final Intake intake = new Intake();
    private final Flap flap = new Flap();
    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime voltTimer = new ElapsedTime();

    private final LimelightSubSystem limelight = new LimelightSubSystem();
    private IMU imu;

    // -1 = flip the aim error into stick direction, see auto-aim below
    private static final double ALIGN_TURN_SIGN = -1;

    private boolean outtakeOn = false;
    private boolean lastA = false;
    private boolean running = false;
    private double volt = 12.0;


    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        driveTrain.HardwareMapSubsystem(hardwareMap);
        outTake.HardwareMapSubsystem(hardwareMap);
        intake.HardwareMapSubsystem(hardwareMap);
        limelight.HardwareMapSubsystem(hardwareMap);
        flap.HardwareMapSubsystem(hardwareMap);

        limelight.startLimelight();
        limelight.switchPipeline(allianceColor);

        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
        ));
        imu.initialize(parameters);

        waitForStart();
        while (opModeIsActive()) {


            if (gamepad1.options || gamepad1.back) {
                imu.resetYaw();
            }

            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double rotation = gamepad1.right_stick_x;

            double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
            if (!fieldCentric) botHeading = 0;
            double rotatedX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
            double rotatedY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);

            // Reapply convention for your drivetrain
            double strafe = rotatedX;
            double drive = -rotatedY;

            // Checks battery every 0.25 sec
            if (voltTimer.seconds() >= 0.25) {
                volt = driveTrain.GetVolt(hardwareMap);
                voltTimer.reset();
            }
            if (gamepad1.dpadUpWasPressed()) {
                Outtake.TARGET_VELOCITY = Math.min(Outtake.TARGET_VELOCITY + Outtake.DPAD_STEP, Outtake.MAX_VELOCITY);
            }
            if (gamepad1.dpadDownWasPressed()) {
                Outtake.TARGET_VELOCITY = Math.max(0, Outtake.TARGET_VELOCITY - Outtake.DPAD_STEP);
            }
            // d-pad left/right moves the flap down/up (used to be the +-10 flywheel tweak)
            if (gamepad1.dpadLeftWasPressed()) flap.down();
            if (gamepad1.dpadRightWasPressed()) flap.up();



            // Right trigger for intake
            if (gamepad1.right_trigger > 0.1) {
                intake.in();
            }
            // ELSE left trigger for getting jammed stuff out
            else if (gamepad1.left_trigger > 0.1) {
                intake.out();
            }
            // LASTLY voids the motor if no trigger is pressed
            else {
                intake.stop();
            }

            // pipeline, tag ids seen, and how many were used for position (0 = tag map problem)
            telemetry.addData("Limelight", limelight.debugInfo());
            double distToCenter = limelight.get3Ddistance();
            if (distToCenter == Integer.MIN_VALUE ){
                telemetry.addData("Vision", "No Tag Seen");
            }
            else{
                telemetry.addData("3D Straight Dist to Center (in)", "%.2f", distToCenter);
            }

            // A toggles flywheel
            if (gamepad1.a && !lastA)
                outtakeOn = !outtakeOn;

            lastA = gamepad1.a;

            if (outtakeOn) {
                outTake.turn_motor(volt,distToCenter);
            } else {
                outTake.stop();
            }
            boolean shoot = gamepad1.right_bumper && outtakeOn && outTake.isReady();

// Right bumper = shoot while held, B = manual feed
            if (shoot || gamepad1.b) {
                outTake.turnServo();
            } else {
                outTake.offServo();
            }

            // same aim as the auton: lines up the SHOOTER (not the robot center), + = target is to the left
            double aimError = limelight.getShooterAimErrorDeg();
            telemetry.addData("Aim error (deg)", aimError == Integer.MIN_VALUE ? "NO TAG" : String.format("%.1f", aimError));

            // Auto-aim when holding Left Bumper (still allows field-centric driving!)
            if (gamepad1.left_bumper && aimError != Integer.MIN_VALUE) {
                // lowered from 0.025 / 0.08 / 0.6: those were tuned when turning was broken (wheels fought, slow).
                // turning is full speed now so the old numbers overshot way to the right
                double kP = 0.012;       // Turn speed proportional to angle error (tune this!)
                double minTurn = 0.05;   // Minimum power to overcome wheel friction (tune this!)
                double deadband = 1.5;   // Stop turning once within +-1.5 degrees

                if (Math.abs(aimError) <= deadband) {
                    rotation = 0.0;
                } else {
                    // right stick + = turn RIGHT but aimError + = turn LEFT, so flip it.
                    // if holding LB spins it AWAY from the tags, change ALIGN_TURN_SIGN to +1
                    double turnPower = ALIGN_TURN_SIGN * ((aimError * kP) + Math.copySign(minTurn, aimError));
                    // Clamp turn power so it never spins too fast
                    rotation = Math.max(-0.35, Math.min(0.35, turnPower));
                }
            }

            driveTrain.MecanumDriveVoltage(drive, strafe, rotation, gamepad1.left_stick_button ? 0.15 : 1,volt);

            // experimental only: shot readiness first so the driver sees it at the top
            if (useShotPhysics) {
                double distIn = limelight.getFloorDistance();
                double needed = ShotPhysics.requiredTicksPerSec(distIn);
                telemetry.addData("SHOT", outTake.shotStatus(distIn, outtakeOn));
                telemetry.addData("D-PAD", outTake.dpadPresses(distIn));
                telemetry.addData("Distance to goal (in)", Double.isNaN(distIn) ? "NO TAG" : String.format("%.1f", distIn));
                telemetry.addData("Needed flywheel (ticks/s)", Double.isNaN(needed) ? "--" : String.format("%.0f", needed));
            }

            flap.update_telemetry(telemetry);

            outTake.update_telemetry(telemetry);
            driveTrain.Telemetry(telemetry);
            telemetry.addData("Heading (deg)", Math.toDegrees(botHeading));
            telemetry.addData("Battery (V)", volt);



            telemetry.update();
        }
        limelight.turnoffLimeLight();
    }
}
