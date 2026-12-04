package org.firstinspires.ftc.teamcode.subsystems;


import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class Constants {

    public static double aimKP = 0.03;
    public static double aimDeadband = 1;
    public static double aimMinPower = 0.12;

    public static double X_POD_OFFSET = 1.73; //inches was 1.25
    public static double Y_POD_OFFSET = -7; //inches

    public static double waitTime = 2.5;

 /*   public double kP = 0.0001;
    public double kD = 0.0;
    public double goalX = 0;
    public double lastError = 0;
    public double angleTolerance = 0.2;
    public final double MAX_POWER = 0.8;
    public double power = 0;
    public final ElapsedTime timer = new ElapsedTime();
    */
public static double turretAimKP = 0.00065;
    public static final double TurretMax = 1.0;
    public static final double TurretMid = 0.5;
    public static final double TurretMin = 0.0;

    public static double LIFT_TIME = 0.13;
    public static double TIME_BETWEEN_SHOTS = 0.5; // was 0.2, 0.25, 0.3

    public static double LAUNCHER_TARGET_VELOCITY = 1700;
    public static double LAUNCHER_MIN_VELOCITY = 1680;

    public static double FAR_LAUNCH_POWER = 1720;//was 1800
    public static double FAR_MIN_VELOCITY = 1700; //MAKE THIS 20rpm LESS THAN ABOVE
    public static double CLOSE_LAUNCH_POWER = 1370;//was 1370
    public static double CLOSE_MIN_VELOCITY = 1350;

    public static double MID_LAUNCH_POWER =1625;//was 1700
    public static double MID_MIN_VELOCITY = 1605; //MAKE THIS 20rpm LESS THAN ABOVE

    public static double TELE_CLOSE_LAUNCH = 1580;//was 1650
    public static double TELE_CLOSE_MIN_LAUNCH = 1560;// MAKE THIS 20rpm LESS THAN ABOVE

    public static double MAX_LAUNCH_POWER = 2000;

    public static double autoLaunchMinDiff = 20;
    public static double nearestBase = 3.0;
    public static double farthestBase = 9.75;

    public static double LaunchPower = 1700;
    public static double TICKS_PER_REV = 28;

    public static double INTAKE_TARGET_VELOCITY = 2000;

    public static double TRANSFER_VELOCITY = 1400;

    public static double OUTTAKE_TARGET_VELOCITY = -2000;
    public static double INTAKE_BURST_SHOT = 2800;

    public static double driveSpeed = 0.9;
    public static double driveSpeedSlow = 0.34;
    public static double rotateSpeed = 0.4;
    public static double odoSlowSpeedMultiple = 0.47;

    public static double Kp = 0.03;
    public static double TOLERANCE_MM = 15.0;
    public static double MIN_POWER = 0.12;
    public static double TOLERANCE_DEGREES = 2.0;

    public static double DRIVE_P = 0.00071; //  applies power based on distance - increase until bot moves past target
    public static double DRIVE_D = 0.00008; // applies brakes to slow down approach - helps prevent wobbling - increase if overshoots, decrease if vibrates

    public static double STRAFE_P = 0.0015; //
    public static double STRAFE_D = 0.0001; //

    public static double TURN_P = 0.01; //we changed it from 0.1 don't ask why it was that high, we don't know either applies power based on distance
    public static double TURN_D = 0.00023; //

    public static double redBearingOffset = 0.0;
    public static double blueBearingOffset = -2.5;

    public static double launchP = 180;
    public static double launchI = 0;
    public static double launchD = 0;
    public static double launchF = 15;

    public static double transferP = 180;
    public static double transferI = 0;
    public static double transferD = 0;
    public static double transferF = 0.6;

    public static double hatchOpen = 0.145;
    public static double hatchClosed = 0.0;

    public static double hatchHoldOpen = 1;

    public static double FlowerLeftUp = 0.41;
    public static double FlowerRightUp = 0.16;
    public static double FlowerLeftDown = 0.16;
    public static double FlowerRightDown = 0.59;

    // Flowers
    public static double FLOWER_DOWN_X = 0;
    public static double FLOWER_DOWN_Y = 0;
    public static double FLOWER_DOWN_H = 0;

    public static double FLOWER_SIDE_X = 0;
    public static double FLOWER_SIDE_Y = 0;
    public static double FLOWER_SIDE_H = 0;

    public static double FLOWER_LINEUP_DOWN_X = 0;
    public static double FLOWER_LINEUP_DOWN_Y = 0;
    public static double FLOWER_LINEUP_DOWN_H = 0;

    public static double FLOWER_LINEUP_SIDE_X = 0;
    public static double FLOWER_LINEUP_SIDE_Y = 0;
    public static double FLOWER_LINEUP_SIDE_H = 0;

    // UP
    public static double RED_UP_START_X = 0;
    public static double RED_UP_START_Y = 400;
    public static double RED_UP_START_H = 0;

    public static double RED_UP_SHOOT_X = 0;
    public static double RED_UP_SHOOT_Y = -403;
    public static double RED_UP_SHOOT_H = 180;

    public static double RED_UP_MIDPOINT_X = 2075;
    public static double RED_UP_MIDPOINT_Y = 1285;
    public static double RED_UP_MIDPOINT_H = 180;

    public static double RED_UP_BACKUP_X = 567;
    public static double RED_UP_BACKUP_Y = 388;
    public static double RED_UP_BACKUP_H = 180;

    public static double RED_UP_STRAFE_X = 508;
    public static double RED_UP_STRAFE_Y = 1770;
    public static double RED_UP_STRAFE_H = 180;

    public static double RED_UP_GARDEN_X = 5;
    public static double RED_UP_GARDEN_Y = 1770;
    public static double RED_UP_GARDEN_H = 180;

    public static double RED_UP_PARK_X = 2146;
    public static double RED_UP_PARK_Y = 1443;
    public static double RED_UP_PARK_H = 0;

    //DOWN
    public static double RED_DOWN_START_X = 3197;
    public static double RED_DOWN_START_Y = 1791;
    public static double RED_DOWN_START_H = 0;

    public static double RED_DOWN_SHOOT_X = 3121;
    public static double RED_DOWN_SHOOT_Y = 407;
    public static double RED_DOWN_SHOOT_H = 180;

    public static double RED_DOWN_PARK_X = 2855;
    public static double RED_DOWN_PARK_Y = 1490;
    public static double RED_DOWN_PARK_H = 0;

}
