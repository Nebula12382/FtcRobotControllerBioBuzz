package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

// the clear plate on top, motor "flap" on expansion hub port 0
// plate HAS to be laying flat when you hit init, that's where the encoder zeros
@Config
public class Flap {
    private DcMotorEx flap;

    // encoder ticks for each spot, tune UP_POS on FTC Dashboard (flip sign if it goes the wrong way)
    public static int DOWN_POS = 0;
    public static int UP_POS = 150; // was 300, cut to half height
    public static double POWER = 0.5;

    public void HardwareMapSubsystem(HardwareMap hardwareMap){
        flap = hardwareMap.get(DcMotorEx.class, "flap");
        flap.setDirection(DcMotor.Direction.REVERSE); // went down instead of up, flipped it
        flap.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flap.setTargetPosition(DOWN_POS);
        flap.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        flap.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        flap.setPower(POWER);
    }

    public void up(){
        flap.setTargetPosition(UP_POS);
    }

    public void down(){
        flap.setTargetPosition(DOWN_POS);
    }

    public void update_telemetry(Telemetry telemetry){
        telemetry.addData("Flap pos / target", flap.getCurrentPosition() + " / " + flap.getTargetPosition());
    }
}
