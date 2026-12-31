package org.firstinspires.ftc.teamcode.Auto.meetTwoMatches;

import static org.firstinspires.ftc.teamcode.subsystems.Constants.servoFlowerLeftUp;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.servoFlowerRightUp;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.timerVoltageWait;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.X_POD_OFFSET;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.Y_POD_OFFSET;
import static org.firstinspires.ftc.teamcode.subsystems.Coordinates.GARDEN_SHOOT_H;
import static org.firstinspires.ftc.teamcode.subsystems.Coordinates.GARDEN_SHOOT_X;
import static org.firstinspires.ftc.teamcode.subsystems.Coordinates.GARDEN_SHOOT_Y;
import static org.firstinspires.ftc.teamcode.subsystems.Coordinates.UP_PARK_H;
import static org.firstinspires.ftc.teamcode.subsystems.Coordinates.UP_PARK_X;
import static org.firstinspires.ftc.teamcode.subsystems.Coordinates.UP_PARK_Y;
import static org.firstinspires.ftc.teamcode.subsystems.Coordinates.UP_START_H;
import static org.firstinspires.ftc.teamcode.subsystems.Coordinates.UP_START_X;
import static org.firstinspires.ftc.teamcode.subsystems.Coordinates.UP_START_Y;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Auto.AutoStateMachine;
import org.firstinspires.ftc.teamcode.Auto.AutoStates;
import org.firstinspires.ftc.teamcode.subsystems.GoBildaPinpointDriver;
import org.firstinspires.ftc.teamcode.subsystems.LauncherSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.PinpointDrive;
import org.firstinspires.ftc.teamcode.subsystems.PoseStorage;

@Autonomous(name = "High Voltage Auto")
@Disabled

public class HighVoltageAuto extends OpMode {

    private PinpointDrive autoDrive;
    private GoBildaPinpointDriver pinpoint;
    private LauncherSubsystem launcher;

    private final AutoStateMachine machine = new AutoStateMachine();

    @Override
    public void init() {

        autoDrive = new PinpointDrive(hardwareMap);

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "Pinpoint");
        pinpoint.setOffsets(X_POD_OFFSET, Y_POD_OFFSET, DistanceUnit.INCH);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.REVERSED,
                GoBildaPinpointDriver.EncoderDirection.REVERSED);
        pinpoint.recalibrateIMU();
        pinpoint.setPosition(new Pose2D(DistanceUnit.MM, UP_START_X, UP_START_Y,
                AngleUnit.DEGREES, UP_START_H));
        pinpoint.update();

        launcher = new LauncherSubsystem(hardwareMap);
        launcher.flowerLeftUp(servoFlowerLeftUp);
        launcher.flowerRightUp(servoFlowerRightUp);

        //used to add steps
        AutoStates s = new AutoStates(autoDrive, pinpoint, launcher);

        //add steps below machine
        machine
                .add(s.launcherOn())
                .add(s.shoot())
                .add(s.sideFlower())
                .add(s.intakeOff())
                .add(s.driveTo("Flower Shoot", GARDEN_SHOOT_X, GARDEN_SHOOT_Y, GARDEN_SHOOT_H))
                .add(s.pause(timerVoltageWait))
                .add(s.shoot())
               // .add(s.garden())
               // .add(s.driveTo("Garden Backup",GARDEN_BACKUP_X, GARDEN_BACKUP_Y, GARDEN_BACKUP_H))
               // .add(s.driveTo("Garden Shoot", GARDEN_SHOOT_X, GARDEN_SHOOT_Y, GARDEN_SHOOT_H))
                //.add(s.shoot())
                .add(s.driveTo("Park", UP_PARK_X, UP_PARK_Y,UP_PARK_H))
                .add(s.savePoseAndStop());
    }
//16 seconds
    @Override
    public void init_loop() {
        pinpoint.update();
        Pose2D pos = pinpoint.getPosition();
        telemetry.addData("Status", "Initialized - PUSH TO TEST");
        telemetry.addData("Steps in routine", machine.size());
        telemetry.addData("X (mm) Front-Back", "%.1f", pos.getX(DistanceUnit.MM));
        telemetry.addData("Y (mm) Left-Right", "%.1f", pos.getY(DistanceUnit.MM));
        telemetry.addData("H (deg)", "%.1f", pos.getHeading(AngleUnit.DEGREES));
        telemetry.update();
    }

    @Override
    public void loop() {
        //refreshes odometry
        pinpoint.update();

        //stores coordinates
        PoseStorage.currentX = pinpoint.getPosX(DistanceUnit.MM);
        PoseStorage.currentY = pinpoint.getPosY(DistanceUnit.MM);
        PoseStorage.currentHeading = pinpoint.getPosition().getHeading(AngleUnit.DEGREES);

        //runs machine code
        machine.update();

        telemetry.addData("Step", "%d / %d  %s",
                Math.min(machine.currentIndex() + 1, machine.size()), machine.size(), machine.currentName());
        telemetry.addData("X", "%.1f", pinpoint.getPosX(DistanceUnit.MM));
        telemetry.addData("Y", "%.1f", pinpoint.getPosY(DistanceUnit.MM));
        telemetry.addData("H", "%.1f", pinpoint.getHeading(AngleUnit.DEGREES));
        telemetry.update();
    }

    @Override
    public void stop() {
    }
}