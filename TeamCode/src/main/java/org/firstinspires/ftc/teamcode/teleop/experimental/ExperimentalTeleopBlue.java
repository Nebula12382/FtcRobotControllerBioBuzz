package org.firstinspires.ftc.teamcode.teleop.experimental;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.teleop.MainTeleop.NebulaTeleop;

// same as Nebula Teleop Blue (same PID and controls) plus the shot physics readouts (SHOT / D-PAD)
// numbers in ShotPhysics are placeholders until we have the robot measurements, dont use at competition
@TeleOp(name = "EXPERIMENTAL Teleop Blue", group = "Experimental")
public class ExperimentalTeleopBlue extends NebulaTeleop {
    public ExperimentalTeleopBlue() {
        super("blue", true, true);
    }
}
