package org.firstinspires.ftc.teamcode.Auto;

import static org.firstinspires.ftc.teamcode.subsystems.Constants.*;
import static org.firstinspires.ftc.teamcode.subsystems.Coordinates.*;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Auto.AutoStateMachine.State;
import org.firstinspires.ftc.teamcode.subsystems.GoBildaPinpointDriver;
import org.firstinspires.ftc.teamcode.subsystems.LauncherSubsystemRookieBot;
import org.firstinspires.ftc.teamcode.subsystems.PinpointDrive;
import org.firstinspires.ftc.teamcode.subsystems.PoseStorage;

public class AutoStates {

    private final PinpointDrive drive;
    private final GoBildaPinpointDriver pinpoint;
    private final LauncherSubsystemRookieBot launcher;

    public AutoStates(PinpointDrive drive, GoBildaPinpointDriver pinpoint, LauncherSubsystemRookieBot launcher){
        this.drive = drive;
        this.pinpoint = pinpoint;
        this.launcher = launcher;
    }

    private abstract static class Step implements State {
        private final String name;
        Step(String name) {this.name = name;}
        @Override public String name() {return name;}
    }

    public State action(String name, Runnable code){
        return new Step(name){
            @Override public boolean run() {code.run(); return true;}
        };
    }

//---------------action states - no timing required----------------
// to use: .add(s.StateName())

    public State launcherOn() {return action("Launcher ON", () -> launcher.setLauncherVelocity(TELE_CLOSE_LAUNCH));}
    public State launcherOff() {return action("Launcher Off", () -> launcher.setLauncherVelocity(0));}

    public State transferOn() {return action("Transfer ON", () -> launcher.setTransferVelocity(TRANSFER_VELOCITY));}
    public State transferOff() {return action("Transfer OFF", () -> launcher.setTransferVelocity(0));}
    public State intakeOn()    { return action("Intake ON",  () -> launcher.setIntakeVelocity(INTAKE_TARGET_VELOCITY));}
    public State intakeOff()   { return action("Intake OFF", () -> launcher.setIntakeVelocity(0));}   
    
    public State flowerUp() {
        return action("Flower Up", () -> {
            launcher.flowerLeftUp(FlowerLeftUp);
            launcher.flowerRightUp(FlowerRightUp);
        });
    }

    public State flowerDown() {
        return action("Flower Down", () -> {
            launcher.flowerLeftDown(FlowerLeftDown);
            launcher.flowerRightDown(FlowerRightDown);
        });
    }

    public State savePoseAndStop() {
        return action("Save pose", () -> {
            drive.stop();
            PoseStorage.currentX = pinpoint.getPosX(DistanceUnit.MM);
            PoseStorage.currentY = pinpoint.getPosY(DistanceUnit.MM);
            PoseStorage.currentHeading = pinpoint.getHeading(AngleUnit.DEGREES);
        });
    }

//------------------Timing----------------
// to use: .add(s.pause(timeinseconds))

    public State pause(double seconds) {
        return new Step("Pause " + seconds + "s") {
            private final ElapsedTime timer = new ElapsedTime();
            @Override public void start() { timer.reset(); }
            @Override public boolean run() { return timer.seconds() >= seconds; }
        };
    }


//-------------------Drive States-------------
//to use: .add(s.driveTo("name", x, y, h, speed))
//speed defaults to driveSpeed
//driveToSlow allows for slow speed
//custom speed can also be set

    public State driveTo(String name, double xMm, double yMm, double headingDeg, double speed) {
        return new Step(name) {
            private final ElapsedTime stuckTimer = new ElapsedTime();
            private double lastX, lastY, lastH;

            //stuck timer
            @Override public void start(){
                stuckTimer.reset();
                lastX = pinpoint.getPosX(DistanceUnit.MM);
                lastY = pinpoint.getPosY(DistanceUnit.MM);
                lastH = pinpoint.getHeading(AngleUnit.DEGREES);
            }

            //finds current position
            @Override public boolean run() {
                double curX = pinpoint.getPosX(DistanceUnit.MM);
                double curY = pinpoint.getPosY(DistanceUnit.MM);
                double curH = pinpoint.getPosition().getHeading(AngleUnit.RADIANS);

            //Goes to position - If successful or stuck, it passes on to next step
                if (drive.runToPosition(curX, curY, curH, xMm, yMm, headingDeg, speed, rotateSpeed)){
                    return true;
                }

                if (stuckTimer.seconds()> 0.5) {
                    double h = pinpoint.getHeading(AngleUnit.DEGREES);
                    boolean stuck = Math.abs(curX - lastX) <5
                                && Math.abs(curY - lastY) < 5
                                 && Math.abs(h - lastH) < 2;
                    if (stuck) return true;
                    lastX = curX; lastY = curY; lastH = h;
                    stuckTimer.reset();
                }
                return false;
                }

                @Override public void end(){drive.stop();}
            };

        }
    public State driveTo(String name, double xMm, double yMm, double headingDeg) {
        return driveTo(name, xMm, yMm, headingDeg, driveSpeed);
    }

    public State driveToSlow(String name, double xMm, double yMm, double headingDeg) {
        return driveTo(name, xMm, yMm, headingDeg, driveSpeedSlow);
    }


//-----------Locked Turret Shooting-----------
//to use: .add(s.shoot())

public State shoot() {
    return new Step("Shoot") {
        private final ElapsedTime timer = new ElapsedTime();
        private boolean hatchIsOpen;

        @Override public void start() {
            hatchIsOpen = false;
            timer.reset();  // TIME_BETWEEN_SHOTS is measured from here
        }

        @Override public boolean run() {
            if (!hatchIsOpen) {
                if (launcher.isLauncherReady() && timer.seconds() > TIME_BETWEEN_SHOTS) {
                    launcher.setTransferVelocity(TRANSFER_VELOCITY);
                    launcher.hatchOpen();
                    hatchIsOpen = true;
                    timer.reset();
                }
                return false;
            }
            return timer.seconds() >= hatchHoldOpen;
        }

        @Override public void end() {
            launcher.hatchClosed();
            launcher.setTransferVelocity(0);
        }
    };
}

}
