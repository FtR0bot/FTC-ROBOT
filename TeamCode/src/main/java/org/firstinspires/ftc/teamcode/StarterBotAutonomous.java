/*   MIT License
 *   Copyright (c) [2026] [Base 10 Assets, LLC]
 *
 *   Permission is hereby granted, free of charge, to any person obtaining a copy
 *   of this software and associated documentation files (the "Software"), to deal
 *   in the Software without restriction, including without limitation the rights
 *   to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *   copies of the Software, and to permit persons to whom the Software is
 *   furnished to do so, subject to the following conditions:

 *   The above copyright notice and this permission notice shall be included in all
 *   copies or substantial portions of the Software.

 *   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *   IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *   FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *   AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *   LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *   OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 *   SOFTWARE.
 */

package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * Autonomous OpMode for the goBILDA® StarterBot.
 *
 * Routine steps:
 * 1. Launch 4 balls with launcher speed set to 1200 ticks/sec and windmillServo running
 *    when launcher velocity reaches at least 1150 ticks/sec.
 * 2. Move backward 306 cm.
 * 3. Turn 90 degrees in place.
 * 4. Move forward 120 cm.
 */

@Autonomous(name = "StarterBot Autonomous", group = "StarterBot")
public class StarterBotAutonomous extends LinearOpMode {

    // Hardware Members
    private DcMotor leftDrive = null;
    private DcMotor rightDrive = null;
    private DcMotorEx launcher = null;
    private DcMotor intake = null;
    private CRServo leftIntakeServo = null;
    private CRServo rightIntakeServo = null;
    private CRServo windmillServo = null;

    private final ElapsedTime runtime = new ElapsedTime();

    // Launcher Velocity Settings
    public static final int LAUNCHER_TARGET_VELOCITY = 1200; // Target ticks per second
    public static final int LAUNCHER_MIN_VELOCITY = 1150;    // Minimum speed to start windmill servo

    // Drivetrain Hardware Specifications (goBILDA Starter Kit defaults)
    static final double COUNTS_PER_MOTOR_REV = 537.7; // goBILDA 5203 Series 312 RPM Yellow Jacket motor
    static final double DRIVE_GEAR_REDUCTION = 1.0;   // Direct drive on wheels
    static final double WHEEL_DIAMETER_CM    = 9.6;   // 96mm diameter goBILDA wheels
    static final double COUNTS_PER_CM        = (COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION) / (WHEEL_DIAMETER_CM * Math.PI);
    static final double TRACK_WIDTH_CM       = 38.4;  // Wheel-to-wheel center distance in cm

    // Speeds for Autonomous Driving
    static final double DRIVE_SPEED = 0.6;
    static final double TURN_SPEED  = 0.5;

    @Override
    public void runOpMode() {

        // 1. Initialize Hardware Mappings
        leftDrive        = hardwareMap.get(DcMotor.class, "left_drive");
        rightDrive       = hardwareMap.get(DcMotor.class, "right_drive");
        intake           = hardwareMap.get(DcMotor.class, "intake");
        launcher         = hardwareMap.get(DcMotorEx.class, "launcher");
        windmillServo    = hardwareMap.get(CRServo.class, "windmill");
        leftIntakeServo  = hardwareMap.get(CRServo.class, "left_intake_servo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "right_intake_servo");

        // Set Motor Directions matching TeleOp configuration
        leftDrive.setDirection(DcMotor.Direction.FORWARD);
        rightDrive.setDirection(DcMotor.Direction.REVERSE);

        leftDrive.setZeroPowerBehavior(BRAKE);
        rightDrive.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);

        // Configure Launcher Motor Velocity Control
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));

        // Initialize Servos
        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);
        windmillServo.setPower(0);

        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);
        windmillServo.setDirection(DcMotorSimple.Direction.REVERSE);

        // Reset Encoders
        leftDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        leftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        telemetry.addData("Status", "Initialized and Ready");
        telemetry.update();

        // Wait for Driver to press START
        waitForStart();

        if (opModeIsActive()) {

            // -------------------------------------------------------------
            // STEP 1: Launch Four Balls
            // -------------------------------------------------------------
            telemetry.addData("Step", "1/4: Launching 4 Balls");
            telemetry.update();

            // Set Launcher to target velocity 1200
            launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);

            // Wait for launcher to spin up to at least 1150 velocity (with 2 sec safety timeout)
            runtime.reset();
            while (opModeIsActive() && (launcher.getVelocity() < LAUNCHER_MIN_VELOCITY) && (runtime.seconds() < 2.0)) {
                telemetry.addData("Status", "Spinning up launcher...");
                telemetry.addData("Velocity", "%.1f / %d", launcher.getVelocity(), LAUNCHER_TARGET_VELOCITY);
                telemetry.update();
                sleep(20);
            }

            // Launcher is up to speed (>= 1150); turn on windmill servo & intake to feed 4 balls
            windmillServo.setPower(1.0);
            intake.setPower(0.5);
            leftIntakeServo.setPower(0.5);
            rightIntakeServo.setPower(0.5);

            // Feed for 4 seconds to launch all 4 balls
            runtime.reset();
            while (opModeIsActive() && runtime.seconds() < 4.0) {
                telemetry.addData("Status", "Launching Balls...");
                telemetry.addData("Launcher Speed", launcher.getVelocity());
                telemetry.update();
                sleep(20);
            }

            // Stop launching mechanism
            windmillServo.setPower(0);
            intake.setPower(0);
            leftIntakeServo.setPower(0);
            rightIntakeServo.setPower(0);
            launcher.setVelocity(0);

            sleep(500); // Brief pause before drive sequence

            // -------------------------------------------------------------
            // STEP 2: Move Backward 306 cm
            // -------------------------------------------------------------
            telemetry.addData("Step", "2/4: Moving Backward 306 cm");
            telemetry.update();

            // Negative distance moves backward
            encoderDrive(DRIVE_SPEED, -306.0, -306.0, 10.0);

            sleep(300);

            // -------------------------------------------------------------
            // STEP 3: Turn 90 Degrees in Place
            // -------------------------------------------------------------
            telemetry.addData("Step", "3/4: Turning 90 Degrees");
            telemetry.update();

            // Calculate distance each wheel must travel to turn 90 degrees in place
            double turnDistanceCm = (Math.PI * TRACK_WIDTH_CM) * (90.0 / 360.0);

            // Turn right in place (+ left, - right)
            encoderDrive(TURN_SPEED, turnDistanceCm, -turnDistanceCm, 5.0);

            sleep(300);

            // -------------------------------------------------------------
            // STEP 4: Move Forward 120 cm
            // -------------------------------------------------------------
            telemetry.addData("Step", "4/4: Moving Forward 120 cm");
            telemetry.update();

            // Positive distance moves forward
            encoderDrive(DRIVE_SPEED, 120.0, 120.0, 5.0);

            // Autonomous Complete
            telemetry.addData("Status", "Autonomous Routine Complete");
            telemetry.update();
            sleep(1000);
        }
    }

    /**
     * Drives a path using encoder counts.
     *
     * @param speed       Target speed (0.0 to 1.0)
     * @param leftCm      Distance for left wheel in centimeters (positive = forward, negative = reverse)
     * @param rightCm     Distance for right wheel in centimeters (positive = forward, negative = reverse)
     * @param timeoutS    Maximum time allowed for motion in seconds
     */
    public void encoderDrive(double speed, double leftCm, double rightCm, double timeoutS) {
        int newLeftTarget;
        int newRightTarget;

        if (opModeIsActive()) {

            // Determine target positions based on current positions
            newLeftTarget = leftDrive.getCurrentPosition() + (int) (leftCm * COUNTS_PER_CM);
            newRightTarget = rightDrive.getCurrentPosition() + (int) (rightCm * COUNTS_PER_CM);

            leftDrive.setTargetPosition(newLeftTarget);
            rightDrive.setTargetPosition(newRightTarget);

            // Enable RUN_TO_POSITION
            leftDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            rightDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);

            runtime.reset();
            leftDrive.setPower(Math.abs(speed));
            rightDrive.setPower(Math.abs(speed));

            // Wait until target is reached or timeout occurs
            while (opModeIsActive() &&
                   (runtime.seconds() < timeoutS) &&
                   (leftDrive.isBusy() && rightDrive.isBusy())) {

                telemetry.addData("Running to", "%7d : %7d", newLeftTarget, newRightTarget);
                telemetry.addData("Currently at", "%7d : %7d", leftDrive.getCurrentPosition(), rightDrive.getCurrentPosition());
                telemetry.update();
            }

            // Stop movement
            leftDrive.setPower(0);
            rightDrive.setPower(0);

            // Restore RUN_USING_ENCODER mode
            leftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            rightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
    }
}
