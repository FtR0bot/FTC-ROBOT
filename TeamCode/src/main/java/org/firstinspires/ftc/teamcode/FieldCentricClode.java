package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp(name = "Field Centric1")
public class FieldCentricClode extends LinearOpMode {

    @Override
    public void runOpMode() {
        DcMotor frontLeft = hardwareMap.get(DcMotor.class, "front_left");
        DcMotor frontRight = hardwareMap.get(DcMotor.class, "front_right");
        DcMotor backLeft = hardwareMap.get(DcMotor.class, "back_left");
        DcMotor backRight = hardwareMap.get(DcMotor.class, "back_right");
        GoBildaPinpointDriver pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        // Daca robotul merge gresit, aici inversezi motoarele
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Robotul trebuie sa stea nemiscat in timpul calibrarii
        pinpoint.resetPosAndIMU();

        telemetry.addLine("Pune robotul cu fata in directia opusa soferului");
        telemetry.update();
        waitForStart();

        double headingZero = 0;

        while (opModeIsActive()) {
            pinpoint.update();
            double heading = pinpoint.getHeading(AngleUnit.RADIANS);

            // Butonul OPTIONS: directia curenta devine "inainte"
            if (gamepad1.options) {
                headingZero = heading;
            }
            double angle = heading - headingZero;

            double y = -gamepad1.left_stick_y;   // inainte / inapoi
            double x = gamepad1.left_stick_x;    // stanga / dreapta
            double rx = gamepad1.right_stick_x;  // rotire

            // Rotim comanda joystickului in functie de unghiul robotului
            double rotX = x * Math.cos(-angle) - y * Math.sin(-angle);
            double rotY = x * Math.sin(-angle) + y * Math.cos(-angle);

            // Pastram puterile intre -1 si 1
            double max = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1.0);

            frontLeft.setPower((rotY + rotX + rx) / max);
            backLeft.setPower((rotY - rotX + rx) / max);
            frontRight.setPower((rotY - rotX - rx) / max);
            backRight.setPower((rotY + rotX - rx) / max);

            telemetry.addData("Unghi (grade)", Math.toDegrees(angle));
            telemetry.addData("Status Pinpoint", pinpoint.getDeviceStatus());
            telemetry.update();
        }
    }
}