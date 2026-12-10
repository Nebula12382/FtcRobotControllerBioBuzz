package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;

//projectile math: how fast the flywheel needs to spin to land a shot from a given distance
//all of these are placeholders, MEASURE them on the robot (tunable live in FTC Dashboard)
@Config
public class ShotPhysics {
    public static double LAUNCH_ANGLE_DEG = 45;    // angle the ball leaves the shooter, up from the floor
    public static double LAUNCH_HEIGHT_IN = 12;    // floor to where the ball leaves the shooter
    // middle of the up-facing CELL opening: official 53.5 in bottom / 65.6 in top (game manual TU12, Figure 9-10)
    public static double GOAL_HEIGHT_IN = 59.5;
    public static double WHEEL_DIAMETER_IN = 4;    // flywheel diameter
    public static double GEAR_RATIO = 1;           // motor turns per flywheel turn
    // ball speed / wheel surface speed. ~0.5 for one wheel + hood, closer to 1 for two wheels.
    // tune this last: shoot at a known distance, bump it until the predicted speed scores
    public static double EFFICIENCY = 0.5;
    // added to the limelight distance (tag cluster center) to get shooter -> goal distance
    public static double DISTANCE_OFFSET_IN = 0;

    static final double G = 386.09;           // gravity, in/s^2
    static final double TICKS_PER_REV = 28;   // motor encoder

    //flywheel ticks/s needed to hit the goal from distIn inches away (horizontal)
    //NaN = can't make it at this launch angle (too close, the ball would pass over or under)
    public static double requiredTicksPerSec(double distIn) {
        double d = distIn + DISTANCE_OFFSET_IN;
        double angle = Math.toRadians(LAUNCH_ANGLE_DEG);
        double rise = GOAL_HEIGHT_IN - LAUNCH_HEIGHT_IN;

        //from y = x tan(a) - g x^2 / (2 v^2 cos^2(a)), solved for v
        double denom = 2 * Math.pow(Math.cos(angle), 2) * (d * Math.tan(angle) - rise);
        if (d <= 0 || denom <= 0) return Double.NaN;
        double ballSpeed = Math.sqrt(G * d * d / denom);

        double wheelRevsPerSec = ballSpeed / EFFICIENCY / (Math.PI * WHEEL_DIAMETER_IN);
        return wheelRevsPerSec * GEAR_RATIO * TICKS_PER_REV;
    }
}
