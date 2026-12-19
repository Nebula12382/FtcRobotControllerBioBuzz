package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

// @Config lets us change the public static numbers live from FTC Dashboard
@Config
public class Outtake {
    // the two flywheel motors that shoot the ball
    private DcMotorEx flywheelPollen, flywheelPollen2;
    // the servo that pushes the ball into the flywheel
    private CRServo pollenServo;

    // ===== speeds (all in ticks per second) =====

    // Top speed we let the driver dial in: 1866 ticks/s = 4000 RPM at 28 ticks/rev (motor free speed is 2800)
    public static final double MAX_VELOCITY = 1866;
    // the speed we want the flywheel to spin at
    public static double TARGET_VELOCITY = 1120;
    // ticks/s per d-pad press in NebulaTeleop
    public static final double DPAD_STEP = 50;

    // the battery voltage our numbers were tuned at
    private static final double NOMINAL_VOLTAGE = 12.0;

    public static final double A = -0.0927969;
    public static final double B = 19.79083;

    public static final double C = 290.83367;

    // ===== PID numbers (tune these on dashboard) =====

    // F: base power to hold TARGET_VELOCITY at 12V
    public static double kF = 0.52285;
    // P: pushes harder the further we are from the target speed
    public static double kP = 0.0034915;
    // I: fixes small errors that stick around over time
    public static double kI = 0.00033035;
    // D: reacts to how fast the error changes (off, speed reading is too noisy)
    public static double kD = 0.00008;

    // times how long since the last loop
    private final ElapsedTime pidTimer = new ElapsedTime();
    // error from last loop, used for D
    private double lastError = 0.0;
    // all the error added up over time, used for I
    public static double integralSum = 0.0;
    // cap so the integral cant grow forever
    public static double MAX_INTEGRAL_SUM = 500.0;

    // how close (ticks/s) counts as "ready to shoot"
    private static final double READY_TOLERANCE = 50;

    // the last power we sent to the motors (for telemetry)
    private double power = 0;

    // the speed turn_motor last aimed for (regression or TARGET_VELOCITY), NaN until it runs
    private double lastTarget = Double.NaN;

    // multiplies the target speed, 1.0 = normal, 0.6 = 60% (outreach uses this)
    public double speedScale = 1.0;
    // multiplies the regression speed (past 40 in), 1.0 = Leo's formula exactly. auton trims it down, teleop doesnt
    public double regressionTrim = 1.0;

    // the actual speed we're aiming for right now
    public double regression(double x){
        return (int) ((A*(x*x)) + (B*x) +C);
    }
    private double target() {
        return TARGET_VELOCITY * speedScale;
    }

    // grab the motors and servo from the robot config, run once at init
    public void HardwareMapSubsystem(HardwareMap hardwareMap) {
        flywheelPollen = hardwareMap.get(DcMotorEx.class, "flywheelPollen");
        flywheelPollen2 = hardwareMap.get(DcMotorEx.class, "flywheelPollen2");
        pollenServo = hardwareMap.get(CRServo.class, "pollenServo");

        // We do our own speed control, encoder still works
        flywheelPollen.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheelPollen2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Coasts instead of braking
        flywheelPollen.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheelPollen2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // integralSum is static so it survives between opmodes. a teleop that ended w the flywheel on
        // left it wound up, and the next opmode overshot after its first shot. start clean every time
        stop();
    }

    // call this every loop to keep the flywheel at the target speed
    // volt = current battery voltage
    public void turn_motor(double volt,double x) {
        double currentTarget = target();
        // how far off are we? positive = too slow, negative = too fast
        if (x<40){
            currentTarget = target();
        }
        else {
            currentTarget = regression(x) * regressionTrim;
        }
        lastTarget = currentTarget;
        double currentVelocity = flywheelPollen.getVelocity();
        double error = currentTarget - currentVelocity;

        // time since last loop in seconds
        double dt = pidTimer.seconds();
        pidTimer.reset();

        // if the loop was paused for a while, dont trust that time gap
        if (dt > 0.2) {
            dt = 0.0;
        }

        // I part: add up the error, but only when we're close to the target
        integralSum += error * dt;
        integralSum = Math.max(-MAX_INTEGRAL_SUM, Math.min(integralSum, MAX_INTEGRAL_SUM));

        // D part: how fast the error is changing
        double derivative = (dt > 0) ? (error - lastError) / dt : 0.0;
        lastError = error;

        // base power for this speed, bumped up when the battery is low
        double feedforward = (kF * speedScale);

        // add it all up, keep it between 0 and 1 (never spin backwards)
        power = feedforward + (kP * error) + (kI * integralSum) + (kD * derivative);
        power = Math.max(0, Math.min(power, 1));

        // motors face opposite ways so one gets negative power
        flywheelPollen.setPower(power);
        flywheelPollen2.setPower(-power);
    }

    // turn the flywheel off and clear the PID memory
    public void stop() {
        power = 0;
        lastTarget = Double.NaN;
        integralSum = 0;
        lastError = 0;
        pidTimer.reset();

        flywheelPollen.setPower(0);
        flywheelPollen2.setPower(0);
    }

    // flywheel speed right now (ticks/s), the auton logs it per shot
    public double getVelocity() {
        return flywheelPollen.getVelocity();
    }

    // true when the flywheel is close enough to target speed to shoot
    public boolean isReady() {
        // checks the speed we're actually aiming for, so it works w the regression too
        return Math.abs(lastTarget - flywheelPollen.getVelocity()) < READY_TOLERANCE;
    }

    //one-word answer for the driver: can we shoot from this distance right now?
    //distIn is NaN when the limelight sees no tag
    public String shotStatus(double distIn, boolean flywheelOn) {
        if (Double.isNaN(distIn)) return "NO TAG";
        // speed the shot needs from this distance
        double needed = ShotPhysics.requiredTicksPerSec(distIn);
        if (Double.isNaN(needed)) return "TOO CLOSE";
        if (needed > MAX_VELOCITY) return "TOO FAR";
        if (!flywheelOn) return "FLYWHEEL OFF (A)";
        // how far the wheel is from that speed
        double diff = needed - flywheelPollen.getVelocity();
        if (Math.abs(diff) < READY_TOLERANCE) return "READY";
        return String.format("%s %.0f", diff > 0 ? "SPEED UP" : "SLOW DOWN", Math.abs(diff));
    }

    //how many d-pad presses move the target to the speed this distance needs
    //counts from the target (what the d-pad changes), not the wheel speed
    public String dpadPresses(double distIn) {
        double needed = ShotPhysics.requiredTicksPerSec(distIn);
        if (Double.isNaN(needed) || needed > MAX_VELOCITY) return "--";
        long presses = Math.round((needed - TARGET_VELOCITY) / DPAD_STEP);
        if (presses == 0) return "ON TARGET";
        return (presses > 0 ? "UP x" : "DOWN x") + Math.abs(presses);
    }

    // show flywheel info on the driver hub
    public void update_telemetry(Telemetry telemetry) {
        telemetry.addData("Outtake target (ticks/s)", target());
        telemetry.addData("Outtake Pollen2 (ticks/s)", flywheelPollen2.getVelocity());
        telemetry.addData("Outtake Pollen (ticks/s)", flywheelPollen.getVelocity());
        telemetry.addData("Outtake error", target() - flywheelPollen.getVelocity());
        telemetry.addData("Outtake power", power);
        telemetry.addData("Outtake ready", isReady());
    }

    // spin the servo to feed a ball into the flywheel
    public void turnServo() {
        pollenServo.setPower(-1.0);
    }

    // stop feeding
    public void offServo() {
        pollenServo.setPower(0.0);
    }
}
