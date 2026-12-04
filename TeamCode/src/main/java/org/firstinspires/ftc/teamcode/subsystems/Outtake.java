package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

@Config
public class Outtake {
    // We need two motors for outtake
    private DcMotorEx flywheelPollen, flywheelPollen2;
    private CRServo pollenServo;

    // Encoder ticks per second at full speed for a 6000 RPM motor (goBILDA Yellow Jacket / REV HD Hex)
    public static final double MAX_VELOCITY = 1866;
    public static double TARGET_VELOCITY = 1500;

    private static final double NOMINAL_VOLTAGE = 12.0;

    public static double kF = 0.53;
    public static double kP = 0.0005;
    public static double kI = 0.00053;
    public static double kD = 0.00000;

    private final ElapsedTime pidTimer = new ElapsedTime();
    private double lastError = 0.0;
    public static double integralSum = 0.0;
    public static double MAX_INTEGRAL_SUM = 500.0;

    private static final double READY_TOLERANCE = 50;

    private double power = 0;

    public double speedScale = 1.0;

    private static Limelight3A limelight;

    private double target() {
        return TARGET_VELOCITY * speedScale;
    }

    public void HardwareMapSubsystem(HardwareMap hardwareMap) {
        flywheelPollen = hardwareMap.get(DcMotorEx.class, "flywheelPollen");
        flywheelPollen2 = hardwareMap.get(DcMotorEx.class, "flywheelPollen2");
        pollenServo = hardwareMap.get(CRServo.class, "pollenServo");
        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        // We do our own speed control, encoder still works
        flywheelPollen.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheelPollen2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Coasts instead of braking
        flywheelPollen.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheelPollen2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        pidTimer.reset();
    }

    public void startLimeLight() {
        limelight.start();
        limelight.pipelineSwitch(0);
    }

    public void turn_motor(double volt) {
        double currentTarget = target();
        double currentVelocity = flywheelPollen.getVelocity();
        double error = currentTarget - currentVelocity;

        double dt = pidTimer.seconds();
        pidTimer.reset();

        if (dt > 0.2) {
            dt = 0.0;
        }

        integralSum += error * dt;
        integralSum = Math.max(-MAX_INTEGRAL_SUM, Math.min(integralSum, MAX_INTEGRAL_SUM));

        double derivative = (dt > 0) ? (error - lastError) / dt : 0.0;
        lastError = error;

        double feedforward = (kF * speedScale) * (NOMINAL_VOLTAGE / volt);

        power = feedforward + (kP * error) + (kI * integralSum) + (kD * derivative);
        power = Math.max(0, Math.min(power, 1));

        flywheelPollen.setPower(power);
        flywheelPollen2.setPower(-power);
    }

    public void stop() {
        power = 0;
        integralSum = 0;
        lastError = 0;
        pidTimer.reset();

        flywheelPollen.setPower(0);
        flywheelPollen2.setPower(0);
    }

    public boolean isReady() {
        return Math.abs(target() - flywheelPollen.getVelocity()) < READY_TOLERANCE;
    }

    public void update_telemetry(Telemetry telemetry) {
        telemetry.addData("Outtake target (ticks/s)", target());
        telemetry.addData("Outtake Pollen2 (ticks/s)", flywheelPollen2.getVelocity());
        telemetry.addData("Outtake Pollen (ticks/s)", flywheelPollen.getVelocity());
        telemetry.addData("Outtake error", target() - flywheelPollen.getVelocity());
        telemetry.addData("Outtake power", power);
        telemetry.addData("Outtake ready", isReady());
    }

    public void turnServo() {
        pollenServo.setPower(-1.0);
    }

    public void offServo() {
        pollenServo.setPower(0.0);
    }
}
