package org.firstinspires.ftc.teamcode.subsystems;


import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class Constants {
    //Auto aim
    public static double AIM_ODO_KP = 0.01;
    public static double AIM_ODO_MIN = 0.08;
    public static double AIM_ODO_MAX = 0.4;
    public static double AIM_ODO_TOLERANCE = 2.0;  // degrees
    public static double AIM_ODO_OFFSET = 0;       // 180 if you shoot out the back 
    public static double aimKP = 0.03;
    public static double aimDeadband = 1;
    public static double aimMinPower = 0.12;

    //timers
    public static double waitTime = .5;
    public static double timerVoltageWait = 7.5;
    public static double timerHatchHoldOpen = 1.25;
    public static double timerFlowerWait = 5;
    public static double timerLiftTime = 0.13;
    public static double TIME_BETWEEN_SHOTS = 0.5; // was 0.2, 0.25, 0.3

    //turret
    public static double turretAimKP = 0.00065;
    public static final double TurretMax = 1.0;
    public static final double TurretMid = 0.5;
    public static final double TurretMin = 0.0;

    //Launcher
    public static double LAUNCHER_TARGET_VELOCITY = 1700;
    public static double LAUNCHER_MIN_VELOCITY = 1680;

    public static double LAUNCH_FAR = 2148;//was 1800
    public static double LAUNCH_FAR_MIN = 2128; //MAKE THIS 20rpm LESS THAN ABOVE

    public static double LAUNCH_MID =2050;//was 1700
    public static double LAUNCH_MID_MIN = 2030; //MAKE THIS 20rpm LESS THAN ABOVE

    public static double LAUNCH_CLOSE = 1998;//was 1650
    public static double LAUNCH_CLOSE_MIN = 1978;// MAKE THIS 20rpm LESS THAN ABOVE

    public static double LAUNCH_INIT = 1998;
    public static double launchAsstMult = 1.0;

    public static double launchP = 80;//was 180
    public static double launchI = 0;
    public static double launchD = 0;
    public static double launchF = 11.694;

    //Intake and transfer
    public static double POWER_INTAKE = 1.0;
    public static double POWER_TRANSFER = 0.8;
    public static double POWER_OUTTAKE = -0.25;

    //drive speed
    public static double SPEED_DRIVE = 1;
    public static double SPEED_SLOW_DRIVE = 0.4;
    public static double SPEED_ROTATE = 0.4;
    public static double teleSlowSpeedMultiple = 0.47;

    //autonomous settings
    public static double Kp = 0.03;
    public static double AUTO_TOLERANCE_MM = 15.0;
    public static double AUTO_MIN_POWER = 0.5;
    public static double AUTO_TOLERANCE_DEGREES = 2.0;

    public static double AUTO_DRIVE_P = 0.0001; //  applies power based on distance - increase until bot moves past target
    public static double AUTO_DRIVE_D = 0.0008; // applies brakes to slow down approach - helps prevent wobbling - increase if overshoots, decrease if vibrates

    public static double AUTO_STRAFE_P = 0.004; //
    public static double AUTO_STRAFE_D = 0.0008; //

    public static double AUTO_TURN_P = 0.01; //we changed it from 0.1 don't ask why it was that high, we don't know either applies power based on distance
    public static double AUTO_TURN_D = 0.00023; //

    public static double AUTO_PASS_RADIUS = 150;     // mm early to move on
    public static double AUTO_PASS_LOOKAHEAD = 400;  // mm to aim beyond the point
    public static double AUTO_PASS_TIMEOUT = 3;      // seconds


    //camera
    public static double redBearingOffset = 0.0;
    public static double blueBearingOffset = -2.5;

    //servo positions
    public static double servoHatchOpen = 0.145;
    public static double servoHatchClosed = 0.0;
    public static double servoFlowerLeftUp = 0.50;
    public static double servoFlowerRightUp = 0.05;
    public static double servoFlowerLeftDown = 0.16;
    public static double servoFlowerRightDown = 0.4;


    //odo pod settings
    public static double X_POD_OFFSET = -1.73; //inches was 1.73
    public static double Y_POD_OFFSET = -6.375; //inches  was -7
    public static double TICKS_PER_REV = 28;
}

