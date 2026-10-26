package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

@Autonomous(name = "Auto Fata 300cm IMU", group = "Auto")
public class AutoFata300 extends LinearOpMode {

    private DcMotor frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive;
    private IMU imu;

    // ---- Constante robot ----
    static final double TICKS_PER_REV  = 537.7;   // Yellow Jacket 19.2:1
    static final double WHEEL_DIAM_CM  = 10.4;    // Mecanum 104 mm
    static final double TICKS_PER_CM   = TICKS_PER_REV / (Math.PI * WHEEL_DIAM_CM);

    // Calibreaza dupa test: distanta_dorita / distanta_reala
    static final double CORRECTION     = 1.0;

    static final double DRIVE_POWER    = 0.6;
    static final double RAMP_CM        = 30;      // accelerare progresiva
    static final double KP_HEADING     = 0.03;    // cresti daca tot deviaza, scazi daca oscileaza
    static final double MAX_STEER      = 0.25;    // limita corectiei

    @Override
    public void runOpMode() {
        frontLeftDrive  = hardwareMap.get(DcMotor.class, "frontLeftDrive");
        frontRightDrive = hardwareMap.get(DcMotor.class, "frontRightDrive");
        backLeftDrive   = hardwareMap.get(DcMotor.class, "backLeftDrive");
        backRightDrive  = hardwareMap.get(DcMotor.class, "backRightDrive");

        frontLeftDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotorSimple.Direction.FORWARD);
        backRightDrive.setDirection(DcMotorSimple.Direction.FORWARD);

        for (DcMotor m : new DcMotor[]{frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        // IMPORTANT: ajusteaza dupa cum e montat Control Hub-ul pe robot
        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
        imu.resetYaw();

        telemetry.addData("Status", "Gata. Apasa START");
        telemetry.update();

        waitForStart();

        if (opModeIsActive()) {
            driveStraightCm(300, DRIVE_POWER, 0.0);
        }
    }

    /**
     * Merge drept pe distanta data, mentinand headingul (in grade).
     * targetHeading = 0 inseamna directia in care a pornit robotul.
     */
    private void driveStraightCm(double distanceCm, double maxPower, double targetHeading) {
        int targetTicks = (int) Math.round(distanceCm * TICKS_PER_CM * CORRECTION);

        setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        while (opModeIsActive()) {
            double avgTicks = (Math.abs(frontLeftDrive.getCurrentPosition())
                    + Math.abs(frontRightDrive.getCurrentPosition())
                    + Math.abs(backLeftDrive.getCurrentPosition())
                    + Math.abs(backRightDrive.getCurrentPosition())) / 4.0;

            if (avgTicks >= targetTicks) break;

            double traveledCm = avgTicks / TICKS_PER_CM;
            double remainingCm = distanceCm - traveledCm;

            // Rampa de accelerare si decelerare
            double rampUp   = Math.min(1.0, 0.25 + traveledCm / RAMP_CM);
            double rampDown = Math.min(1.0, 0.25 + remainingCm / RAMP_CM);
            double power = maxPower * Math.min(rampUp, rampDown);

            // Corectie heading: eroare pozitiva = robotul a deviat spre dreapta
            double error = angleWrap(targetHeading - getHeading());
            double steer = clip(error * KP_HEADING, -MAX_STEER, MAX_STEER);

            // Deviat dreapta -> stanga mai incet, dreapta mai repede (vireaza stanga)
            double leftPower  = clip(power - steer, -1, 1);
            double rightPower = clip(power + steer, -1, 1);

            frontLeftDrive.setPower(leftPower);
            backLeftDrive.setPower(leftPower);
            frontRightDrive.setPower(rightPower);
            backRightDrive.setPower(rightPower);

            telemetry.addData("Heading", "%.1f", getHeading());
            telemetry.addData("Eroare", "%.1f", error);
            telemetry.addData("Distanta cm", "%.0f / %.0f", traveledCm, distanceCm);
            telemetry.addData("L/R power", "%.2f / %.2f", leftPower, rightPower);
            telemetry.update();
        }

        stopMotors();
    }

    // ---- Ajutatoare ----
    private double getHeading() {
        YawPitchRollAngles a = imu.getRobotYawPitchRollAngles();
        return a.getYaw(AngleUnit.DEGREES);
    }

    private double angleWrap(double deg) {
        while (deg > 180)  deg -= 360;
        while (deg < -180) deg += 360;
        return deg;
    }

    private double clip(double v, double min, double max) {
        return Math.max(min, Math.min(max, v));
    }

    private void setMode(DcMotor.RunMode mode) {
        frontLeftDrive.setMode(mode);
        frontRightDrive.setMode(mode);
        backLeftDrive.setMode(mode);
        backRightDrive.setMode(mode);
    }

    private void stopMotors() {
        frontLeftDrive.setPower(0);
        frontRightDrive.setPower(0);
        backLeftDrive.setPower(0);
        backRightDrive.setPower(0);
    }
}