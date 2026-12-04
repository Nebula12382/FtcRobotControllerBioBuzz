package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp
public class NebulaTeleopRobotCentric extends NebulaTeleop {
	@Override
	public void runOpMode() throws InterruptedException {
		fieldCentric = false;
		super.runOpMode();
	}
}
