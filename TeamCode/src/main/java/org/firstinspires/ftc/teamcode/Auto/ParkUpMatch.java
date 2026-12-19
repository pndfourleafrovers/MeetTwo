package org.firstinspires.ftc.teamcode.Auto;

import static org.firstinspires.ftc.teamcode.subsystems.Constants.FlowerLeftUp;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.FlowerRightUp;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.MID_MIN_VELOCITY;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.X_POD_OFFSET;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.Y_POD_OFFSET;
import static org.firstinspires.ftc.teamcode.subsystems.Coordinates.DOWN_PARK_H;
import static org.firstinspires.ftc.teamcode.subsystems.Coordinates.DOWN_PARK_X;
import static org.firstinspires.ftc.teamcode.subsystems.Coordinates.DOWN_PARK_Y;
import static org.firstinspires.ftc.teamcode.subsystems.Coordinates.DOWN_SHOOT_H;
import static org.firstinspires.ftc.teamcode.subsystems.Coordinates.DOWN_SHOOT_X;
import static org.firstinspires.ftc.teamcode.subsystems.Coordinates.DOWN_SHOOT_Y;
import static org.firstinspires.ftc.teamcode.subsystems.Coordinates.DOWN_START_H;
import static org.firstinspires.ftc.teamcode.subsystems.Coordinates.DOWN_START_X;
import static org.firstinspires.ftc.teamcode.subsystems.Coordinates.DOWN_START_Y;
import static org.firstinspires.ftc.teamcode.subsystems.Coordinates.UP_MIDPOINT_H;
import static org.firstinspires.ftc.teamcode.subsystems.Coordinates.UP_MIDPOINT_X;
import static org.firstinspires.ftc.teamcode.subsystems.Coordinates.UP_MIDPOINT_Y;
import static org.firstinspires.ftc.teamcode.subsystems.Coordinates.UP_SHOOT_H;
import static org.firstinspires.ftc.teamcode.subsystems.Coordinates.UP_SHOOT_X;
import static org.firstinspires.ftc.teamcode.subsystems.Coordinates.UP_SHOOT_Y;
import static org.firstinspires.ftc.teamcode.subsystems.Coordinates.UP_START_H;
import static org.firstinspires.ftc.teamcode.subsystems.Coordinates.UP_START_X;
import static org.firstinspires.ftc.teamcode.subsystems.Coordinates.UP_START_Y;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.subsystems.GoBildaPinpointDriver;
import org.firstinspires.ftc.teamcode.subsystems.LauncherSubsystemRookieBot;
import org.firstinspires.ftc.teamcode.subsystems.PinpointDrive;
import org.firstinspires.ftc.teamcode.subsystems.PoseStorage;

@Autonomous(name = "PARK DOWN MATCH")
@Disabled

public class ParkUpMatch extends OpMode {

    private PinpointDrive autoDrive;
    private GoBildaPinpointDriver pinpoint;
    private LauncherSubsystemRookieBot launcher;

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
        pinpoint.setPosition(new Pose2D(DistanceUnit.MM, DOWN_START_X, DOWN_START_Y,
                AngleUnit.DEGREES, DOWN_START_H));
        pinpoint.update();

        launcher = new LauncherSubsystemRookieBot(hardwareMap);
        launcher.flowerLeftUp(FlowerLeftUp);
        launcher.flowerRightUp(FlowerRightUp);

        //used to add steps
        AutoStates s = new AutoStates(autoDrive, pinpoint, launcher);

        //add steps below machine
        machine
                .add(s.launcherOn())
                .add(s.driveTo("Under", UP_SHOOT_X, UP_SHOOT_Y, 180))
                .add(s.driveTo("Line Up", UP_SHOOT_X, UP_SHOOT_Y, UP_SHOOT_H))
                .add(s.shoot())
                .add(s.sideFlower())
                .add(s.driveTo("Midpoint", UP_MIDPOINT_X, UP_MIDPOINT_Y, UP_MIDPOINT_H))
                .add(s.intakeOff())
                .add(s.driveTo("Down Shoot", DOWN_SHOOT_X, DOWN_SHOOT_Y, DOWN_SHOOT_H))
                .add(s.shoot())
                .add(s.intakeOff())
                .add(s.driveTo("Park", DOWN_PARK_X, DOWN_PARK_Y, DOWN_PARK_H))
                .add(s.savePoseAndStop());
    }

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