package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Autonomous: shoot 4 balls -> drive forward 240 cm -> strafe left 120 cm -> stop.
 * 4-wheel mecanum drive, encoder-based (RUN_TO_POSITION).
 *
 * TUNE the constants in the "CONFIG" section for your own robot.
 */
@Autonomous(name = "Auto Mecanum: Shoot 4 + Drive", group = "Competition")
public class AutoMecanumShoot extends LinearOpMode {

    // ===================== CONFIG (adjust for your robot) =====================
    // Hardware map names
    private static final String FL_NAME = "frontLeft";
    private static final String FR_NAME = "frontRight";
    private static final String BL_NAME = "backLeft";
    private static final String BR_NAME = "backRight";
    private static final String SHOOTER_NAME = "shooter";
    private static final String FEEDER_NAME = "feeder";

    // Drivetrain geometry (example: goBILDA 312 RPM motors + 96 mm mecanum wheels)
    private static final double TICKS_PER_MOTOR_REV = 537.7;
    private static final double GEAR_REDUCTION = 1.0;      // external gearing (1.0 = direct)
    private static final double WHEEL_DIAMETER_CM = 9.6;
    private static final double TICKS_PER_CM =
            (TICKS_PER_MOTOR_REV * GEAR_REDUCTION) / (Math.PI * WHEEL_DIAMETER_CM);

    // Mecanum wheels slip when strafing, so you need more ticks for the same distance.
    // Measure on the field: if the robot strafes 100 cm when asked for 120, use 1.2.
    private static final double STRAFE_CORRECTION = 1.15;

    private static final double DRIVE_POWER = 0.6;

    // Shooter
    private static final double SHOOTER_VELOCITY = 1500;    // ticks/second, tune!
    private static final double SHOOTER_TOLERANCE = 40;     // ticks/second
    private static final long SPINUP_TIMEOUT_MS = 3000;
    private static final int BALLS_TO_SHOOT = 4;

    // Feeder servo positions
    private static final double FEEDER_REST = 0.0;
    private static final double FEEDER_PUSH = 0.5;
    private static final long FEEDER_PUSH_MS = 300;
    private static final long FEEDER_RETURN_MS = 400;
    // =========================================================================

    private DcMotorEx frontLeft, frontRight, backLeft, backRight;
    private DcMotorEx shooter;
    private Servo feeder;

    @Override
    public void runOpMode() {
        initHardware();

        telemetry.addData("Status", "Initialized - waiting for START");
        telemetry.update();
        waitForStart();

        if (opModeIsActive()) {
            shootBalls(BALLS_TO_SHOOT);       // 1) shoot 4 balls
            driveForward(240);                // 2) forward 240 cm
            strafeLeft(120);                  // 3) left 120 cm
            stopAll();                        // 4) stop
        }

        stopAll();
        telemetry.addData("Status", "Done");
        telemetry.update();
    }

    // ------------------------------------------------------------------ init
    private void initHardware() {
        frontLeft = hardwareMap.get(DcMotorEx.class, FL_NAME);
        frontRight = hardwareMap.get(DcMotorEx.class, FR_NAME);
        backLeft = hardwareMap.get(DcMotorEx.class, BL_NAME);
        backRight = hardwareMap.get(DcMotorEx.class, BR_NAME);
        shooter = hardwareMap.get(DcMotorEx.class, SHOOTER_NAME);
        feeder = hardwareMap.get(Servo.class, FEEDER_NAME);

        // Left side motors are mounted mirrored, so reverse them
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);

        for (DcMotorEx m : new DcMotorEx[]{frontLeft, frontRight, backLeft, backRight}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        }

        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setDirection(DcMotorSimple.Direction.FORWARD);

        feeder.setPosition(FEEDER_REST);
    }

    // ------------------------------------------------------------ shooting
    private void shootBalls(int count) {
        shooter.setVelocity(SHOOTER_VELOCITY);

        for (int i = 1; i <= count && opModeIsActive(); i++) {
            waitForShooterSpeed();
            if (!opModeIsActive()) break;

            // push one ball into the shooter
            feeder.setPosition(FEEDER_PUSH);
            sleep(FEEDER_PUSH_MS);
            feeder.setPosition(FEEDER_REST);
            sleep(FEEDER_RETURN_MS);

            telemetry.addData("Shooting", "Ball %d / %d", i, count);
            telemetry.update();
        }

        shooter.setVelocity(0);
        shooter.setPower(0);
    }

    private void waitForShooterSpeed() {
        long start = System.currentTimeMillis();
        while (opModeIsActive()
                && Math.abs(shooter.getVelocity() - SHOOTER_VELOCITY) > SHOOTER_TOLERANCE
                && System.currentTimeMillis() - start < SPINUP_TIMEOUT_MS) {
            telemetry.addData("Shooter velocity", "%.0f / %.0f", shooter.getVelocity(), SHOOTER_VELOCITY);
            telemetry.update();
            idle();
        }
    }

    // ------------------------------------------------------------- driving
    private void driveForward(double cm) {
        int ticks = (int) Math.round(cm * TICKS_PER_CM);
        // all wheels spin forward
        driveTicks(ticks, ticks, ticks, ticks);
    }

    private void strafeLeft(double cm) {
        int ticks = (int) Math.round(cm * TICKS_PER_CM * STRAFE_CORRECTION);
        // strafe left: FL back, FR forward, BL forward, BR back
        driveTicks(-ticks, ticks, ticks, -ticks);
    }

    /** Moves each wheel by the given number of encoder ticks (relative) and waits until done. */
    private void driveTicks(int fl, int fr, int bl, int br) {
        frontLeft.setTargetPosition(frontLeft.getCurrentPosition() + fl);
        frontRight.setTargetPosition(frontRight.getCurrentPosition() + fr);
        backLeft.setTargetPosition(backLeft.getCurrentPosition() + bl);
        backRight.setTargetPosition(backRight.getCurrentPosition() + br);

        setDriveMode(DcMotor.RunMode.RUN_TO_POSITION);
        setDrivePower(DRIVE_POWER);

        while (opModeIsActive() && (frontLeft.isBusy() || frontRight.isBusy()
                || backLeft.isBusy() || backRight.isBusy())) {
            telemetry.addData("FL", frontLeft.getCurrentPosition() + " -> " + frontLeft.getTargetPosition());
            telemetry.addData("FR", frontRight.getCurrentPosition() + " -> " + frontRight.getTargetPosition());
            telemetry.addData("BL", backLeft.getCurrentPosition() + " -> " + backLeft.getTargetPosition());
            telemetry.addData("BR", backRight.getCurrentPosition() + " -> " + backRight.getTargetPosition());
            telemetry.update();
            idle();
        }

        setDrivePower(0);
        setDriveMode(DcMotor.RunMode.RUN_USING_ENCODER);
        sleep(150); // let the robot settle
    }

    private void setDriveMode(DcMotor.RunMode mode) {
        frontLeft.setMode(mode);
        frontRight.setMode(mode);
        backLeft.setMode(mode);
        backRight.setMode(mode);
    }

    private void setDrivePower(double p) {
        frontLeft.setPower(p);
        frontRight.setPower(p);
        backLeft.setPower(p);
        backRight.setPower(p);
    }

    private void stopAll() {
        setDrivePower(0);
        shooter.setPower(0);
        feeder.setPosition(FEEDER_REST);
    }
}