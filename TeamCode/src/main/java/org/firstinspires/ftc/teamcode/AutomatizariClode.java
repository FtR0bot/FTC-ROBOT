package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@TeleOp(name = "Automatizari clode")
public class AutomatizariClode extends LinearOpMode {

    // ====== DE SETAT DE TINE (in cm si grade, in sistemul de coordonate al odometriei) ======
    // Originea (0,0) = punctul unde porneste robotul, X = inainte, Y = stanga (cum masoara Pinpoint)
    // Pozitia de start a robotului pe teren:
    static final double START_X_CM = 0;
    static final double START_Y_CM = 0;
    static final double START_HEADING_DEG = 0;

    // Pozitia centrului cosului (tintei) fata de aceeasi origine:
    static final double GOAL_X_CM = 150;
    static final double GOAL_Y_CM = 0;

    // Rotire automata
    static final double KP_TURN = 1.2;          // cat de agresiv se roteste
    static final double MAX_TURN_POWER = 0.6;
    static final double MIN_TURN_POWER = 0.08;  // sa nu ramana blocat aproape de tinta
    static final double AIM_TOLERANCE_DEG = 2.0;

    // Aruncare
    static final double LAUNCH_POWER_BASE = 0.80;
    static final double LAUNCH_POWER_PER_CM = 0.0; // pune >0 pentru putere in functie de distanta
    static final double SPINUP_SECONDS = 1.2;
    static final double FEED_POWER = 1.0;

    // Intake
    static final double INTAKE_POWER = 1.0;
    static final double INTAKE_SERVO_POWER = 1.0;
    // ========================================================================================

    @Override
    public void runOpMode() {
        DcMotor frontLeft = hardwareMap.get(DcMotor.class, "front_left");
        DcMotor frontRight = hardwareMap.get(DcMotor.class, "front_right");
        DcMotor backLeft = hardwareMap.get(DcMotor.class, "back_left");
        DcMotor backRight = hardwareMap.get(DcMotor.class, "back_right");
        GoBildaPinpointDriver pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        // ATENTIE: presupun ca launcher, transfer si transfer2 sunt motoare (DcMotor).
        // Daca la tine sunt CRServo, schimba tipul si setPower ramane la fel.
        DcMotor launcher = hardwareMap.get(DcMotor.class, "launcher");
        DcMotor transfer = hardwareMap.get(DcMotor.class, "transfer");
        DcMotor transfer2 = hardwareMap.get(DcMotor.class, "transfer2");

        // ATENTIE: presupun ca intake e motor, iar servourile de intake sunt CRServo (rotatie continua).
        // Daca sunt servouri normale (Servo), spune-mi si schimb codul.
        DcMotor intake = hardwareMap.get(DcMotor.class, "intake");
        CRServo leftIntakeServo = hardwareMap.get(CRServo.class, "left_intake_servo");
        CRServo rightIntakeServo = hardwareMap.get(CRServo.class, "right_intake_servo");

        // Cele doua servouri sunt montate in oglinda, deci unul trebuie inversat.
        // Daca un servo trage piesa in loc sa o impinga, muta REVERSE pe celalalt.
        leftIntakeServo.setDirection(DcMotorSimple.Direction.FORWARD);
        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);
        transfer2.setDirection(DcMotorSimple.Direction.REVERSE);

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Robotul sta nemiscat la calibrare
        pinpoint.resetPosAndIMU();
        sleep(300);
        pinpoint.setPosition(new Pose2D(DistanceUnit.CM, START_X_CM, START_Y_CM,
                AngleUnit.DEGREES, START_HEADING_DEG));

        telemetry.addLine("Gata. Robotul trebuie sa fie pe pozitia de start.");
        telemetry.update();
        waitForStart();

        double headingZero = 0;
        ElapsedTime aimTimer = new ElapsedTime();
        boolean wasAiming = false;

        while (opModeIsActive()) {
            pinpoint.update();
            double heading = pinpoint.getHeading(AngleUnit.RADIANS);   // unghi real pe teren
            double posX = pinpoint.getPosX(DistanceUnit.CM);
            double posY = pinpoint.getPosY(DistanceUnit.CM);

            // OPTIONS: directia curenta devine "inainte" pentru condus (nu afecteaza tintirea)
            if (gamepad1.options) {
                headingZero = heading;
            }
            double angle = heading - headingZero;

            // Deplasare field-centric (ca in codul tau)
            double y = gamepad1.left_stick_y;
            double x = -gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x;

            // ===== Tintire + aruncare: tine apasat R1 (PlayStation) =====
            boolean aiming = gamepad1.right_bumper;
            double dx = GOAL_X_CM - posX;
            double dy = GOAL_Y_CM - posY;
            double distance = Math.hypot(dx, dy);
            double errorDeg = 0;
            boolean aligned = false;

            if (aiming) {
                if (!wasAiming) {
                    aimTimer.reset(); // incepe turarea launcherului
                }
                double targetHeading = Math.atan2(dy, dx);
                double error = normalizeAngle(targetHeading - heading);
                errorDeg = Math.toDegrees(error);
                aligned = Math.abs(errorDeg) < AIM_TOLERANCE_DEG;

                // Rotatia automata inlocuieste stickul drept.
                // Semnul e minus pentru ca in codul tau rx pozitiv roteste robotul spre dreapta.
                // Daca robotul fuge de tinta in loc sa se roteasca spre ea, scoate minusul.
                double turn = -KP_TURN * error;
                if (!aligned) {
                    turn = Math.signum(turn) * Math.max(Math.abs(turn), MIN_TURN_POWER);
                } else {
                    turn = 0;
                }
                rx = Math.max(-MAX_TURN_POWER, Math.min(MAX_TURN_POWER, turn));

                double launchPower = Math.min(1.0, LAUNCH_POWER_BASE + LAUNCH_POWER_PER_CM * distance);
                launcher.setPower(launchPower);

                boolean ready = aligned && aimTimer.seconds() > SPINUP_SECONDS;
                transfer.setPower(ready ? FEED_POWER : 0);
                transfer2.setPower(ready ? FEED_POWER : 0);
            } else {
                launcher.setPower(0);
                transfer.setPower(0);
                transfer2.setPower(0);
            }
            wasAiming = aiming;

            // ===== Intake: L1 = aspira piese, L2 = scoate piese (invers) =====
            double intakePower = 0;
            if (gamepad1.left_bumper) {
                intakePower = INTAKE_POWER;
            } else if (gamepad1.left_trigger > 0.5) {
                intakePower = -INTAKE_POWER;
            }
            intake.setPower(intakePower);
            leftIntakeServo.setPower(intakePower * INTAKE_SERVO_POWER);
            rightIntakeServo.setPower(intakePower * INTAKE_SERVO_POWER);

            double rotX = x * Math.cos(-angle) - y * Math.sin(-angle);
            double rotY = x * Math.sin(-angle) + y * Math.cos(-angle);

            double max = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1.0);

            frontLeft.setPower((rotY + rotX + rx) / max);
            backLeft.setPower((rotY - rotX + rx) / max);
            frontRight.setPower((rotY - rotX - rx) / max);
            backRight.setPower((rotY + rotX - rx) / max);

            telemetry.addData("Poz X/Y (cm)", "%.1f / %.1f", posX, posY);
            telemetry.addData("Unghi robot (grade)", Math.toDegrees(heading));
            telemetry.addData("Distanta la cos (cm)", distance);
            telemetry.addData("Eroare tintire (grade)", errorDeg);
            telemetry.addData("Aliniat", aligned);
            telemetry.update();
        }
    }

    // Aduce unghiul in intervalul [-PI, PI]
    private static double normalizeAngle(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }
}