package org.firstinspires.ftc.teamcode.Auto;

import static org.firstinspires.ftc.teamcode.subsystems.Constants.FLOWER_DOWN_H;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.FLOWER_DOWN_X;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.FLOWER_DOWN_Y;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.FLOWER_LINEUP_DOWN_H;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.FLOWER_LINEUP_DOWN_X;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.FLOWER_LINEUP_DOWN_Y;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.FlowerLeftUp;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.FlowerRightUp;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.RED_DOWN_PARK_H;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.RED_DOWN_PARK_X;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.RED_DOWN_PARK_Y;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.RED_DOWN_SHOOT_H;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.RED_DOWN_SHOOT_X;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.RED_DOWN_SHOOT_Y;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.RED_UP_GARDEN_H;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.RED_UP_GARDEN_X;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.RED_UP_GARDEN_Y;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.RED_UP_MIDPOINT_H;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.RED_UP_MIDPOINT_X;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.RED_UP_MIDPOINT_Y;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.RED_UP_START_H;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.RED_UP_START_X;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.RED_UP_START_Y;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.RED_UP_STRAFE_H;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.RED_UP_STRAFE_X;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.RED_UP_STRAFE_Y;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.X_POD_OFFSET;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.Y_POD_OFFSET;
import static org.firstinspires.ftc.teamcode.subsystems.Constants.waitTime;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.subsystems.GoBildaPinpointDriver;
import org.firstinspires.ftc.teamcode.subsystems.LauncherSubsystemRookieBot;
import org.firstinspires.ftc.teamcode.subsystems.PinpointDrive;

@Autonomous(name = "Down Flower - SM", group = "Red")
public class DownFlowerSM extends OpMode {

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
        pinpoint.setPosition(new Pose2D(DistanceUnit.MM, RED_UP_START_X, RED_UP_START_Y,
                AngleUnit.DEGREES, RED_UP_START_H));
        pinpoint.update();

        launcher = new LauncherSubsystemRookieBot(hardwareMap);
        launcher.flowerLeftUp(FlowerLeftUp);
        launcher.flowerRightUp(FlowerRightUp);

        //used to add steps
        AutoStates s = new AutoStates(autoDrive, pinpoint, launcher);

        //add steps below machine
        machine
                .add(s.launcherOn())
                .add(s.shoot())

                .add(s.driveTo("Flower Line Up", FLOWER_LINEUP_DOWN_X, FLOWER_LINEUP_DOWN_Y, FLOWER_LINEUP_DOWN_H))
                .add(s.flowerDown())
                .add(s.intakeOn())
                .add(s.transferOn())
                .add(s.driveToSlow("Flower Pickup", FLOWER_DOWN_X, FLOWER_DOWN_Y, FLOWER_DOWN_H))
                .add(s.pause(waitTime))

                .add(s.driveTo("Flower Backup", FLOWER_LINEUP_DOWN_X, FLOWER_LINEUP_DOWN_Y, FLOWER_LINEUP_DOWN_H))
                .add(s.flowerUp())
                .add(s.driveTo("Shooting Position", RED_DOWN_SHOOT_X, RED_DOWN_SHOOT_Y, RED_DOWN_SHOOT_H))
                .add(s.shoot())
                .add(s.intakeOff())
                .add(s.transferOff())

                .add(s.driveTo("Midpoint", RED_UP_MIDPOINT_X, RED_UP_MIDPOINT_Y, RED_UP_MIDPOINT_H))
                .add(s.driveTo("Park", RED_DOWN_PARK_X, RED_DOWN_PARK_Y, RED_DOWN_PARK_H))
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