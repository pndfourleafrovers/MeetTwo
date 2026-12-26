package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.subsystems.Constants.*;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

public class LauncherSubsystem {

    private DcMotorEx launcher;
    private DcMotorEx launchAsst;
    private DcMotorEx transfer;
    private DcMotorEx intake;
    private Servo FlowerLeft;
    private Servo FlowerRight;
    private Servo Hatch;


    public LauncherSubsystem(HardwareMap hardwareMap) {
        intake = hardwareMap.get(DcMotorEx.class, "Intake_motor");
        launcher = hardwareMap.get(DcMotorEx.class, "Launcher_motor");
        launchAsst = hardwareMap.get(DcMotorEx.class, "LaunchAsst_motor");
        transfer = hardwareMap.get(DcMotorEx.class, "Transfer_motor");
        Hatch = hardwareMap.get(Servo.class, "Hatch_servo");
        FlowerLeft = hardwareMap.get(Servo.class, "Left_flower_servo");
        FlowerRight = hardwareMap.get(Servo.class, "Right_flower_servo");

        launcher.setDirection(DcMotorEx.Direction.REVERSE);
        launchAsst.setDirection(DcMotorEx.Direction.FORWARD);
        transfer.setDirection(DcMotorEx.Direction.REVERSE);
        intake.setDirection(DcMotor.Direction.FORWARD);

        launcher.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        launchAsst.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);

        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launchAsst.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        launcher.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        launchAsst.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        launcher.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(launchP, launchI, launchD, launchF));

        launchAsst.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(launchP, launchI, launchD, launchF));


        transfer.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);



    }

    public void setLauncherVelocity(double velocity) {
        launcher.setVelocity(velocity);
        launchAsst.setVelocity(velocity * launchAsstMult);
    }

    public double getLauncherVelocity() {
        return launcher.getVelocity();
    }
    public boolean isLauncherReady() {
        return launcher.getVelocity() >= LAUNCH_CLOSE_MIN;
    }

    public void hatchOpen() {
        Hatch.setPosition(servoHatchOpen);
        //launchAsst.setVelocity(TRANSFER_VELOCITY);
    }

    public void hatchClosed() {
        Hatch.setPosition(servoHatchClosed);
    }

    public void flowerRightUp(double FlowerRightUp) {
        FlowerRight.setPosition(FlowerRightUp);
    }

    public void flowerRightDown(double FlowerRightDown) {
        FlowerRight.setPosition(FlowerRightDown);
    }

    public void flowerLeftUp(double FlowerLeftUp) {
        FlowerLeft.setPosition(FlowerLeftUp);
    }

    public void flowerLeftDown(double FlowerLeftDown) {
        FlowerLeft.setPosition(FlowerLeftDown);
    }
    public void setIntakePower(double power) {
        intake.setPower(power);
    }

    public void setTransferPower(double power) {
        transfer.setPower(power);
    }

    public double getIntakePower() {
        return intake.getPower();
    }

    public double getTransferPower() {
        return transfer.getPower();
    }

    public double getIntakeCurrent(){
        return intake.getCurrent(CurrentUnit.AMPS);
    }

    public void stopAll() {
        launcher.setVelocity(0);
        transfer.setPower(0);
        intake.setPower(0);
    }
}
