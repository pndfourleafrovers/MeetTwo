package org.firstinspires.ftc.teamcode.subsystems;


import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class Constants {

    public static double aimKP = 0.03;
    public static double aimDeadband = 1;
    public static double aimMinPower = 0.12;

    public static double X_POD_OFFSET = -1.73; //inches was 1.73
    public static double Y_POD_OFFSET = -6.375; //inches  was -7

    public static double waitTime = .5;
    public static double VoltageWait = 7.5;

 /*   public double kP = 0.0001;
    public double kD = 0.0;
    public double goalX = 0;
    public double lastError = 0;
    public double angleTolerance = 0.2;
    public final double MAX_POWER = 0.8;
    public double power = 0;
    public final ElapsedTime timer = new ElapsedTime();
    */

    //Autolock
    public static double AIM_ODO_KP = 0.01;
    public static double AIM_ODO_MIN = 0.08;
    public static double AIM_ODO_MAX = 0.4;
    public static double AIM_ODO_TOLERANCE = 2.0;  // degrees
    public static double AIM_ODO_OFFSET = 0;       // 180 if you shoot out the back 

    public static double PASS_RADIUS = 150;     // mm early to move on
    public static double PASS_LOOKAHEAD = 400;  // mm to aim beyond the point
    public static double PASS_TIMEOUT = 3;      // seconds


public static double turretAimKP = 0.00065;

public static double flowerWait = 5;
    public static final double TurretMax = 1.0;
    public static final double TurretMid = 0.5;
    public static final double TurretMin = 0.0;

    public static double LIFT_TIME = 0.13;
    public static double TIME_BETWEEN_SHOTS = 0.5; // was 0.2, 0.25, 0.3

    public static double LAUNCHER_TARGET_VELOCITY = 1700;
    public static double LAUNCHER_MIN_VELOCITY = 1680;

    public static double FAR_LAUNCH_POWER = 2148;//was 1800
    public static double FAR_MIN_VELOCITY = 2128; //MAKE THIS 20rpm LESS THAN ABOVE
    public static double CLOSE_LAUNCH_POWER = 1370;//was 1370
    public static double CLOSE_MIN_VELOCITY = 1350;

    public static double MID_LAUNCH_POWER =2050;//was 1700
    public static double MID_MIN_VELOCITY = 2030; //MAKE THIS 20rpm LESS THAN ABOVE

    public static double TELE_CLOSE_LAUNCH = 1998;//was 1650
    public static double TELE_CLOSE_MIN_LAUNCH = 1978;// MAKE THIS 20rpm LESS THAN ABOVE

    public static double MAX_LAUNCH_POWER = 2000;

    public static double autoLaunchMinDiff = 20;
    public static double nearestBase = 3.0;
    public static double farthestBase = 9.75;

    public static double LaunchPower = 1998;
    public static double TICKS_PER_REV = 28;

    public static double INTAKE_TARGET_VELOCITY = 2800;

    public static double TRANSFER_VELOCITY = 2400;

    public static double OUTTAKE_TARGET_VELOCITY = -2000;
    public static double INTAKE_BURST_SHOT = 2800;

    public static double driveSpeed = 1;
    public static double driveSpeedSlow = 0.34;
    public static double rotateSpeed = 0.4;
    public static double odoSlowSpeedMultiple = 0.47;

    public static double Kp = 0.03;
    public static double TOLERANCE_MM = 15.0;
    public static double MIN_POWER = 0.5;
    public static double TOLERANCE_DEGREES = 2.0;

    public static double DRIVE_P = 0.00071; //  applies power based on distance - increase until bot moves past target
    public static double DRIVE_D = 0.00008; // applies brakes to slow down approach - helps prevent wobbling - increase if overshoots, decrease if vibrates

    public static double STRAFE_P = 0.0015; //
    public static double STRAFE_D = 0.0001; //

    public static double TURN_P = 0.01; //we changed it from 0.1 don't ask why it was that high, we don't know either applies power based on distance
    public static double TURN_D = 0.00023; //

    public static double redBearingOffset = 0.0;
    public static double blueBearingOffset = -2.5;

    public static double launchP = 80;//was 180
    public static double launchI = 0;
    public static double launchD = 0;
    public static double launchF = 11.694;


    public static double hatchOpen = 0.145;
    public static double hatchClosed = 0.0;

    public static double hatchHoldOpen = 1.25;

    public static double FlowerLeftUp = 0.50;
    public static double FlowerRightUp = 0.05;
    public static double FlowerLeftDown = 0.16;
    public static double FlowerRightDown = 0.4;

}

