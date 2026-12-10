package org.firstinspires.ftc.teamcode.teleop.MainTeleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.DriveTrain;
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
    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime voltTimer = new ElapsedTime();

    private final LimelightSubSystem limelight = new LimelightSubSystem();
    private IMU imu;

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

            // A toggles flywheel
            if (gamepad1.a && !lastA)
                outtakeOn = !outtakeOn;

            lastA = gamepad1.a;

            if (outtakeOn) {
                outTake.turn_motor(volt);
            } else {
                outTake.stop();
            }

            if (gamepad1.right_bumper && !running && outtakeOn && outTake.isReady()) {
                outTake.turnServo();
                timer.reset();
                running = true;
            }

            if (running && timer.seconds() >= 2.0) {
                outTake.offServo();
                running = false;
            }
            // B is manual feed; don't shut off the servo while the right bumper feed is running
            if (gamepad1.b) {
                outTake.turnServo();
            } else if (!running) {
                outTake.offServo();
            }

            double aimError = limelight.getAngleToClusterDeg();

            // Auto-aim when holding Left Bumper (still allows field-centric driving!)
            if (gamepad1.left_bumper && aimError != Integer.MIN_VALUE) {
                double kP = 0.025;       // Turn speed proportional to angle error (tune this!)
                double minTurn = 0.08;   // Minimum power to overcome wheel friction (tune this!)
                double deadband = 1.5;   // Stop turning once within +-1.5 degrees

                if (Math.abs(aimError) <= deadband) {
                    rotation = 0.0;
                } else {
                    double turnPower = (aimError * kP) + Math.copySign(minTurn, aimError);
                    // Clamp turn power so it never spins too fast
                    rotation = Math.max(-0.6, Math.min(0.6, turnPower));
                }
            }

            driveTrain.MecanumDriveVoltage(drive, strafe, rotation, gamepad1.left_stick_button ? 0.15 : 1, volt);

            // experimental only: shot readiness first so the driver sees it at the top
            if (useShotPhysics) {
                double distIn = limelight.getFloorDistance();
                double needed = ShotPhysics.requiredTicksPerSec(distIn);
                telemetry.addData("SHOT", outTake.shotStatus(distIn, outtakeOn));
                telemetry.addData("D-PAD", outTake.dpadPresses(distIn));
                telemetry.addData("Distance to goal (in)", Double.isNaN(distIn) ? "NO TAG" : String.format("%.1f", distIn));
                telemetry.addData("Needed flywheel (ticks/s)", Double.isNaN(needed) ? "--" : String.format("%.0f", needed));
            }

            outTake.update_telemetry(telemetry);
            driveTrain.Telemetry(telemetry);
            telemetry.addData("Heading (deg)", Math.toDegrees(botHeading));
            telemetry.addData("Battery (V)", volt);

            if (!useShotPhysics) {
                double distToCenter = limelight.get3Ddistance();
                if (distToCenter == Integer.MIN_VALUE ){
                    telemetry.addData("Vision", "No Tag Seen");
                }
                else{
                    telemetry.addData("3D Straight Dist to Center (in)", "%.2f", distToCenter);
                }
            }

            telemetry.update();
        }
        limelight.turnoffLimeLight();
    }
}
