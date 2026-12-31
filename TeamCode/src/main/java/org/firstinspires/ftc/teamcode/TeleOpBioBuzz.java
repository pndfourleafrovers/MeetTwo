
package org.firstinspires.ftc.teamcode;

import static com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.Register.X_POSITION;
import static com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.Register.Y_POSITION;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.*;
import static org.firstinspires.ftc.teamcode.subsystems.Coordinates.*;
//import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.DrivetrainSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
//import org.firstinspires.ftc.teamcode.subsystems.LauncherSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LauncherSubsystem;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.subsystems.GoBildaPinpointDriver;
import org.firstinspires.ftc.teamcode.subsystems.PoseStorage;


//odometry IMU
@TeleOp(name = "TeleOp", group = "TeleOp")

@Configurable
public class TeleOpBioBuzz extends LinearOpMode {
    //Declares DrivetrainSubsystem to handle motor functions
    private DrivetrainSubsystem drivetrain = null;
    // private AprilTagWebcam aprilTagWebcam;
    private TelemetryManager panelsTelemetry;
    private LauncherSubsystem launcherSubsystem;

    private TurretSubsystem turretSubsystem;

    //------------------------------Variables----------------------------
    //initializes variables
    private boolean slowMode = false;
    private double powerMultiplier = 1.0;
    private double minVelocity = LAUNCH_CLOSE_MIN;
    private boolean manualPowerOverride = true;
    private double autoLaunchPower = LAUNCH_INIT;
    private boolean flowerArm = false;
    private boolean turretLock = false;
    private boolean transferToggle = true;


    @Override
    public void runOpMode() {

        drivetrain = new DrivetrainSubsystem(hardwareMap);
        launcherSubsystem = new LauncherSubsystem(hardwareMap);
        turretSubsystem = new TurretSubsystem(hardwareMap);
        launcherSubsystem.flowerLeftUp(servoFlowerLeftUp);
        launcherSubsystem.flowerRightUp(servoFlowerRightUp);

        //Start Encoder
        //Drive
        drivetrain.stopAndResetEncoders();

        // Wait for the game to start (driver presses PLAY)
        telemetry.addData("Status", "Initialized");
        telemetry.update();
        //panelsTelemetry.update();

        //odometry setup
        GoBildaPinpointDriver pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "Pinpoint");
        pinpoint.setOffsets(X_POD_OFFSET, Y_POD_OFFSET, DistanceUnit.INCH);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.REVERSED,
            GoBildaPinpointDriver.EncoderDirection.REVERSED);
        pinpoint.setPosition(new Pose2D(DistanceUnit.MM, PoseStorage.currentX, PoseStorage.currentY,
            AngleUnit.DEGREES, PoseStorage.currentHeading));

        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

        waitForStart();
        turretSubsystem.centerTurret();


        // run until the end of the match (driver presses STOP)
        while (opModeIsActive()) {


//------------------------------------------------------------GAMEPAD-1-----------------------

            // POV Mode uses left joystick to go forward & strafe, and right joystick to rotate.
            double axial = gamepad1.left_stick_y;  // Note: pushing stick forward gives negative value
            double lateral = gamepad1.left_stick_x;
            double yaw = -gamepad1.right_stick_x;

            // Combine the joystick requests for each axis-motion to determine each wheel's power.
            // Set up a variable for each drive wheel to save the power level for telemetry.
            //New code for adding vectors

            double forward = -axial;
            double strafe = -lateral;
            double turn = yaw;


            double maxDriveSpeed = 1.0;

            double driveMagnitude = Math.hypot(forward, strafe);

            if (driveMagnitude > maxDriveSpeed) {
                forward = (forward / driveMagnitude) * maxDriveSpeed;
                strafe = (strafe / driveMagnitude) * maxDriveSpeed;
            }

            double leftFrontPower = forward - strafe - turn;
            double rightFrontPower = forward + strafe + turn;
            double leftBackPower = forward + strafe - turn;
            //change to - turn if robot is spinning strangely or drifts
            double rightBackPower = forward - strafe + turn;

            double max = Math.max(1.0, Math.abs(leftFrontPower));
            max = Math.max(max, Math.abs(rightFrontPower));
            max = Math.max(max, Math.abs(leftBackPower));
            max = Math.max(max, Math.abs(rightBackPower));

            leftFrontPower /= max;
            rightFrontPower /= max;
            leftBackPower /= max;
            rightBackPower /= max;

            drivetrain.setMotorPower(leftFrontPower * powerMultiplier, rightFrontPower * powerMultiplier, leftBackPower * powerMultiplier, rightBackPower * powerMultiplier);

            if (gamepad1.left_bumper) {
                if (!slowMode) {
                    slowMode = true;
                    powerMultiplier = teleSlowSpeedMultiple; // was 0.3, 0.2
                }
            } else {
                if (slowMode) {
                    slowMode = false;
                    powerMultiplier = 1.0;
                }
            }

            //odometry based aim
            pinpoint.update();   // every loop, even when not aiming

            double robotX = pinpoint.getPosX(DistanceUnit.MM);
            boolean useFront = robotX < AIM_SPLIT_X;

            double targetX = useFront ? RED_HIVE_FRONT_X : RED_HIVE_BACK_X;
            double targetY = useFront ? RED_HIVE_FRONT_Y : RED_HIVE_BACK_Y;

            double dx = targetX - robotX;
            double dy = targetY - pinpoint.getPosY(DistanceUnit.MM);


            double targetHeading = Math.toDegrees(Math.atan2(dy, dx)) + AIM_ODO_OFFSET;

            double aimError = targetHeading - pinpoint.getPosition().getHeading(AngleUnit.DEGREES);
            while (aimError > 180) aimError -= 360;
            while (aimError <= -180) aimError += 360;

            turretSubsystem.aimAtAngle(aimError);


        /*
            if (gamepad1.rightBumperWasPressed()) {
                turretSubsystem.aimAtAngle(turretLock ? aimError : TurretMid);
                turretLock = !turretLock;
            }
        */

            if (gamepad1.xWasPressed()) {
                launcherSubsystem.flowerLeftDown(flowerArm ? servoFlowerLeftUp : servoFlowerLeftDown);
                launcherSubsystem.flowerRightDown(flowerArm ? servoFlowerRightUp : servoFlowerRightDown);
                flowerArm = !flowerArm;
            }


            /*
            dpadUp = "+x" = 3207, h = 0;
            dpadDown = x = 0, h = 0;
            dpadLeft = "+y" = 1651, h = 0;
            dpadRight = "-y" = -1651, h = 0;
             */
            //fix code below
            /*
            if (gamepad1.dpad_up) {
                pinpoint.setPosition(3207, Y_POSITION, 0);
            } else if (gamepad1.dpad_down) {
                pinpoint.setPosition(0, Y_POSITION, 0);
            } else if (gamepad1.dpad_left) {
                pinpoint.setPosition(X_POSITION, 1651, 0);
            } else if (gamepad1.dpad_right) {
                pinpoint.setPosition(X_POSITION, -1651, 0);
        }
            */

            if (gamepad1.right_trigger > 0) {
                launcherSubsystem.setIntakePower(POWER_INTAKE);
                launcherSubsystem.setTransferPower(POWER_TRANSFER);
            } else if (gamepad1.left_trigger > 0) {
                launcherSubsystem.setIntakePower(POWER_OUTTAKE);
            } else if (gamepad2.x) {
                launcherSubsystem.setIntakePower(POWER_INTAKE);
                launcherSubsystem.setTransferPower(POWER_TRANSFER);
            } else {
                launcherSubsystem.setIntakePower(0);
                launcherSubsystem.setTransferPower(0);
            }

            //---------------------------------------GAMEPAD-2-----------------------

            if (gamepad2.x) {
                launcherSubsystem.hatchOpen();
            } else {
                launcherSubsystem.hatchClosed();
            }


            if (gamepad2.left_trigger > 0) {
                launcherSubsystem.setLauncherVelocity(LAUNCH_INIT);
            } else {
                launcherSubsystem.setLauncherVelocity(0);
            }

            if (gamepad2.dpad_up) {
                LAUNCH_INIT = LAUNCH_FAR;
                minVelocity = LAUNCH_FAR_MIN;
            } else if (gamepad2.dpad_left) {
                LAUNCH_INIT = LAUNCH_MID;
                minVelocity = LAUNCH_MID_MIN;
            } else if (gamepad2.dpad_down) {
                LAUNCH_INIT = LAUNCH_CLOSE;
                minVelocity = LAUNCH_CLOSE_MIN;
            }
//---------------------------------------------------------Telemetry-------------------------------
            //Figure RPM
            //Launcher
            double launcherVelocity = launcherSubsystem.getLauncherVelocity();
            double launchAsstVelocity = launcherSubsystem.getTransferPower();
            double intakeVelocity = launcherSubsystem.getIntakePower();
            //Launcher
            double launcherPRM = (launcherVelocity / TICKS_PER_REV) * 60;
            double launchAsstRPM = (launchAsstVelocity / TICKS_PER_REV) * 60;
            //Intake
            double intakeRPM = (intakeVelocity / TICKS_PER_REV) * 60;

            //Raw Speed
            //Drive
            //Launcher
            telemetry.addData("-----------Launch Distance", "");
            //telemetry.addData("Goal Distance Feet","%2f",distanceFeet == -1 ? 0.0:distanceFeet);
            telemetry.addData("Auto Launch Power", "%2f", autoLaunchPower);
            telemetry.addData("Manual Override", manualPowerOverride ? "ON" : "OFF");
            telemetry.addData("Launcher", "%2f", launcherVelocity);
            telemetry.addData("Launch Asst", "%2f", launchAsstVelocity);
            //panelsTelemetry.addData("Launcher Velocity", launcherVelocity);
            //panelsTelemetry.addData("Launch Asst Velocity", launchAsstVelocity);
            //Intake


            //RPM
            //telemetry.addData("-----RPM----", "");
            //telemetry.addData("Launcher RPM", "%2f", launcherPRM);
            //telemetry.addData("LaunchAsst RPM", "%2f", launchAsstRPM);
            /*//Intake
            telemetry.addData("Actual Intake Velocity", "%2f", launcherSubsystem.getIntakePower());
            telemetry.addData("Expected Intake Velocity", POWER_INTAKE); */

            telemetry.addData("Pose", "%.0f, %.0f, %.1f", pinpoint.getPosX(DistanceUnit.MM),
                    pinpoint.getPosY(DistanceUnit.MM), pinpoint.getPosition().getHeading(AngleUnit.DEGREES));
            telemetry.addData("Aim error", "%.1f", aimError);

            telemetry.addData("Aiming at", useFront ? "RED_FRONT" : "RED_BACK");

            telemetry.update();

            //panelsTelemetry.debug("Current: ", launcherSubsystem.getIntakeCurrent());
            //panelsTelemetry.addData("Current", launcherSubsystem.getIntakeCurrent());
            panelsTelemetry.update(telemetry);


        }
    }
}