package org.firstinspires.ftc.teamcode.auton.experimental;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

// EXPERIMENTAL far start route: forward 2 in, shoot 4, then left 44 in, forward 82 in. logic is in ShootAndParkAuton
@Autonomous(name = "Blue FAR Start Shoot + Park", group = "Experimental")
public class ShootAndParkFarBlue extends ShootAndParkAuton {
    public ShootAndParkFarBlue() {
        super("blue", true);
    }
}
