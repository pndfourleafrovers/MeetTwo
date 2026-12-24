/*
Turret Servo Tuning OpMode.

The turret rides on TWO standard positional servos ganged on ONE axis (ServoFront + ServoBack).
Because they are physically coupled - and often mounted mirrored - a setPosition() value that
centers one servo will NOT center the other. This OpMode lets you jog each servo live, find the
position where they mechanically agree, and read the exact position/angle values off telemetry so
you can record the turret's starting placement.

The servos are configured for 300 degrees of travel (not 360), so setPosition(0.0..1.0) maps to
0..300 degrees. Telemetry shows both the raw position and the approximate angle.

Controls (gamepad1):
  dpad up / down  - jog the selected servo(s) by the current step (up = +, down = -)
  left bumper     - toggle step size: fine 0.01 (~3 deg) <-> coarse 0.05 (~15 deg)
  x               - select ServoRight only
  b               - select ServoLeft only
  y               - select BOTH (jog moves them together, same direction)
  a               - snap both servos to 0.50 (center / known reference)
 */

package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;


@TeleOp(name = "TurretServoTuning", group = "tuning")
public class TurretServoTuning extends LinearOpMode {

    // Which servo(s) the jog controls move.
    private enum Selection { BOTH, RIGHT, LEFT }

    // Servos are configured for 300 deg of travel, so position 0.0..1.0 => 0..300 deg.
    private static final double SERVO_RANGE_DEGREES = 300.0;

    private static final double FINE_STEP = 0.01;   // ~3 deg
    private static final double COARSE_STEP = 0.05; // ~15 deg
    private static final double CENTER = 0.5;

    private Servo ServoRight = null;
    private Servo ServoLeft = null;

    // Commanded positions (start centered). Always clamped to [0.0, 1.0].
    private double posRight = CENTER;
    private double posLeft = CENTER;

    private Selection selected = Selection.BOTH;
    private double step = FINE_STEP;

    // Previous-loop button states for edge detection (one tap = one action).
    private boolean prevUp = false;
    private boolean prevDown = false;
    private boolean prevLb = false;
    private boolean prevX = false;
    private boolean prevB = false;
    private boolean prevY = false;
    private boolean prevA = false;

    @Override
    public void runOpMode() {

        ServoRight = hardwareMap.get(Servo.class, "Turret_right_servo");
        ServoLeft = hardwareMap.get(Servo.class, "Turret_left_servo");

        // Apply the starting (centered) positions before start.
        ServoRight.setPosition(posRight);
        ServoLeft.setPosition(posLeft);

        telemetry.addData("Status", "Initialized - press PLAY");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {

            // ----- Read gamepad with edge detection -----
            boolean up = gamepad1.dpad_up;
            boolean down = gamepad1.dpad_down;
            boolean lb = gamepad1.left_bumper;
            boolean x = gamepad1.x;
            boolean b = gamepad1.b;
            boolean y = gamepad1.y;
            boolean a = gamepad1.a;

            // Selection changes
            if (x && !prevX) selected = Selection.RIGHT;
            if (b && !prevB) selected = Selection.LEFT;
            if (y && !prevY) selected = Selection.BOTH;

            // Step size toggle
            if (lb && !prevLb) {
                step = (step == FINE_STEP) ? COARSE_STEP : FINE_STEP;
            }

            // Center snap (both servos)
            if (a && !prevA) {
                posRight = CENTER;
                posLeft = CENTER;
            }

            // Jog the selected servo(s)
            if (up && !prevUp) jogSelected(step);
            if (down && !prevDown) jogSelected(-step);

            // Store states for next loop
            prevUp = up;
            prevDown = down;
            prevLb = lb;
            prevX = x;
            prevB = b;
            prevY = y;
            prevA = a;

            // ----- Apply positions (clamped) -----
            posRight = clamp(posRight);
            posLeft = clamp(posLeft);
            ServoRight.setPosition(posRight);
            ServoLeft.setPosition(posLeft);

            // ----- Telemetry -----
            telemetry.addData("Controls", "dpad=jog  LB=step  x=Right b=Left y=Both  a=center");
            telemetry.addData("Selected", selected);
            telemetry.addData("Step", "%.2f  (~%.1f deg)", step, step * SERVO_RANGE_DEGREES);
            telemetry.addLine();
            telemetry.addData("ServoRight", "pos %.3f   (~%.1f deg)", posRight, posRight * SERVO_RANGE_DEGREES);
            telemetry.addData("ServoLeft", "pos %.3f   (~%.1f deg)", posLeft, posLeft * SERVO_RANGE_DEGREES);
            telemetry.update();
        }
    }

    /** Applies a delta to whichever servo(s) are currently selected. */
    private void jogSelected(double delta) {
        switch (selected) {
            case RIGHT:
                posRight += delta;
                break;
            case LEFT:
                posLeft += delta;
                break;
            case BOTH:
            default:
                posRight += delta;
                posLeft += delta;
                break;
        }
    }

    /** Clamps a servo position into the valid [0.0, 1.0] range. */
    private double clamp(double value) {
        return Math.max(0.0, Math.min(1.0, value));
    }
}
