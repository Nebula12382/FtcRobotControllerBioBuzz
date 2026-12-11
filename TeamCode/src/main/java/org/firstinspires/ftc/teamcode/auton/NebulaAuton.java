package org.firstinspires.ftc.teamcode.auton;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.roadrunner.MecanumDrive;

//starter auton, draw the path in MeepMeepTesting first then copy it here
@Autonomous(name = "NebulaAuton", group = "auton")
public class NebulaAuton extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        //where the robot starts on the field (x, y in inches, heading in radians)
        Pose2d startPose = new Pose2d(0, 0, 0);
        MecanumDrive drive = new MecanumDrive(hardwareMap, startPose);

        //build the path before start so it doesnt lag at the start of auton
        Action path = drive.actionBuilder(startPose)
                .lineToX(24)
                .turn(Math.toRadians(90))
                .splineTo(new Vector2d(48, 24), Math.toRadians(90))
                .build();

        waitForStart();
        if (isStopRequested()) return;

        Actions.runBlocking(path);
    }
}
