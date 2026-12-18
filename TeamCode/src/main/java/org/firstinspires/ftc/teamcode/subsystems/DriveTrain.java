//imports modules for later use
package org.firstinspires.ftc.teamcode.subsystems;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import com.qualcomm.robotcore.hardware.HardwareMap.*;


public class DriveTrain{

    //inits the DCmotor variables for later use
    private DcMotor frontLeft, frontRight, backLeft, backRight;

    private static final double NOMINAL_VOLTAGE = 12.0;


    //Maps the DC motors from the driverstation and the control hub
    public void HardwareMapSubsystem(HardwareMap hardwareMap){

        frontLeft = hardwareMap.get(DcMotor.class,"fl");
        frontRight = hardwareMap.get(DcMotor.class, "fr");
        backLeft = hardwareMap.get(DcMotor.class,"bl");
        backRight = hardwareMap.get(DcMotor.class,"br");

        //sets the behavior when there is 0 power to brake
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }




    public double GetVolt(HardwareMap hardwareMap) {
        double lowest = Double.MAX_VALUE;

        for (VoltageSensor sensor : hardwareMap.voltageSensor) {

            double voltage = sensor.getVoltage();

            if (voltage > 0 && voltage < lowest) {
                lowest = voltage;
            }

        }
        return ((lowest== Double.MAX_VALUE) ? 12.0: lowest);
    }





    //Used for teleop to make sure the driver can trottle it's own power
    public void MecanumDrive(double drive, double strafe, double rotation, double speed){

        //scales all powers down together so none go past 1, which the SDK would clip and throw off the turning
        double max = Math.max(Math.abs(drive) + Math.abs(strafe) + Math.abs(rotation), 1);

        // heads up: the config names dont match where the motors really are (see roadrunner MecanumDrive):
        // "fl" = right front, "fr" = left front, "bl" = right back, "br" = left back.
        // rotation used to spin the fronts against the backs (slow turning), fixed on frontRight + backLeft.
        // + rotation = turn right
        frontLeft.setPower((drive + strafe + rotation) / max * speed);
        frontRight.setPower((drive - strafe - rotation) / max * speed);
        backLeft.setPower((drive - strafe + rotation) / max * speed);
        backRight.setPower((drive + strafe - rotation) / max * speed);

    }


    //Function for auton when voltage is key
    //volt is the battery voltage from GetVolt(); a lower battery gets slightly more power so the robot moves the same
    //capped at 1 so turning doesnt get messed up
    public void MecanumDriveVoltage(double drive, double strafe, double rotation, double speed, double volt){

        MecanumDrive(drive, strafe, rotation, Math.min(speed * NOMINAL_VOLTAGE / volt, 1));

    }


    //displays the telemetry data for teleop when testing
    public void Telemetry(Telemetry telemetry){

        // labeled by the config name, real spot in ()
        telemetry.addData("fl (really right front) power", frontLeft.getPower());
        telemetry.addData("fr (really left front) power", frontRight.getPower());
        telemetry.addData("bl (really right back) power", backLeft.getPower());
        telemetry.addData("br (really left back) power", backRight.getPower());

    }
}