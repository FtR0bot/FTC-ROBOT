package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@TeleOp(name = "Odometry Test", group = "Test")
public class OdometryTest extends OpMode {

    // ============================================================
    // ALLIANCE: set to true for RED, false for BLUE.
    // This is the firsth thing to change when you switch alliances.
    // ============================================================
    private static final boolean ALLIANCE_IS_RED = true;

    // ============================================================
    // ODOMETRY: goBILDA Pinpoint on the Driver Station device "pinpoint".
    // Switch this string if your config uses a different name.
    // ============================================================
    private static final String PINPOINT_NAME = "pinpoint";

    // ---------------- Hardware ----------------
    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;
    private GoBildaPinpointDriver pinpoint;
    private DcMotorEx launcher;
    private DcMotor transfer;

    // ---------------- BIOBUZZ field geometry (from the Competition Manual layout) ----------------
    // Field: 365.76 cm square, origin at centre, +x toward the blue alliance wall,
    // +y away from the audience. Hive pivots sit at x = +/-32.375 cm, y = 0.
    // A cell arm is 54.5 cm long and rests at 30 deg, so its opening is
    // 54.5*cos(30) = 47.2 cm out along y from the pivot.
    private static final double HIVE_PIVOT_X_CM = 32.375;
    private static final double CELL_OPENING_Y_CM = 47.2;

    // Which cell is currently facing up. At match start: red = audience (-y),
    // blue = rear (+y). Press A to register a hive tip and switch targets.
    private boolean audienceCellUp = ALLIANCE_IS_RED;

    // Robot 1 start spot: touching the alliance wall, facing the hive.
    // Red starts at field (-155, -30) facing +x; blue at (+155, +30) facing -x.
    private static final double START_X_CM = 155.0;
    private static final double START_Y_CM = ALLIANCE_IS_RED ? -30.0 : 30.0;

    // Stop driving this far from the cell opening and shoot from there.
    private static final double SHOOT_RANGE_CM = 130.0;  // ~4.3 ft, inside the flywheel's range
    private static final double DRIVE_POWER = 0.45;
    private static final double TURN_KP = 2.0;

    // ---------------- Auto-shoot ----------------
    private enum AutoState { IDLE, DRIVE, AIM, SPINUP, FEED }
    private AutoState autoState = AutoState.IDLE;
    private final ElapsedTime autoTimer = new ElapsedTime();
    private double targetXcm;
    private double targetYcm;
    private boolean lastShoot = false;
    private boolean lastTip = false;
    private boolean lastReset = false;

    private static final double LAUNCHER_VELOCITY = 1100;   // ticks/s (Autonomie.java)
    private static final double LAUNCHER_TOLERANCE = 50;
    private static final double SPINUP_TIMEOUT_S = 3.0;
    private static final double FEED_TIME_S = 3.0;
    private static final double DRIVE_TIMEOUT_S = 6.0;
    private static final double AIM_TIMEOUT_S = 3.0;
    private static final double AIM_TOLERANCE_RAD = Math.toRadians(3.0);

    // ---------------- Pose from the Pinpoint (cm, CCW heading) ----------------
    private double posXcm = 0.0;   // forward from reset
    private double posYcm = 0.0;   // left from reset
    private double headingRad = 0.0; // CCW, 0 = facing the hive at reset

    @Override
    public void init() {
        frontLeft = hardwareMap.get(DcMotor.class, "front_left");
        frontRight = hardwareMap.get(DcMotor.class, "front_right");
        backLeft = hardwareMap.get(DcMotor.class, "back_left");
        backRight = hardwareMap.get(DcMotor.class, "back_right");

        // Match Drivetrain.kt / FieldCentric.java motor directions.
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);

        frontLeft.setZeroPowerBehavior(BRAKE);
        frontRight.setZeroPowerBehavior(BRAKE);
        backLeft.setZeroPowerBehavior(BRAKE);
        backRight.setZeroPowerBehavior(BRAKE);

        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Three-wheel odometry is handled inside the Pinpoint.
        // Offsets/resolution are stored on the device from its normal config,
        // same as FieldCentric.java and FildCentricFull.java.
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, PINPOINT_NAME);
        pinpoint.resetPosAndIMU();

        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        launcher.setDirection(DcMotorSimple.Direction.FORWARD);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(40, 0, 0, 12.5));
        launcher.setVelocity(0);

        transfer = hardwareMap.get(DcMotor.class, "transfer");
        transfer.setDirection(DcMotorSimple.Direction.FORWARD);
        transfer.setZeroPowerBehavior(BRAKE);
        transfer.setPower(0);

        resetPose();

        telemetry.addData("Status", "Initialized - Pinpoint odometry ready");
        telemetry.addLine("B = shoot all balls. A = hive tip. Y = reset pose.");
        telemetry.update();
    }

    @Override
    public void start() {
        resetPose();
        lastShoot = false;
        lastTip = false;
        lastReset = false;
    }

    @Override
    public void loop() {
        boolean shoot = gamepad1.b;
        boolean tip = gamepad1.a;
        boolean reset = gamepad1.y;

        // A registers a hive tip: switch which cell we aim at. Ignored mid-shot.
        if (tip && !lastTip && autoState == AutoState.IDLE) {
            audienceCellUp = !audienceCellUp;
        }
        // Y resets the Pinpoint pose (and recalibrates its IMU); robot must be still.
        if (reset && !lastReset && autoState == AutoState.IDLE) {
            resetPose();
        }
        // B is a one-shot trigger: each press fires one volley. Not a toggle.
        if (shoot && !lastShoot && autoState == AutoState.IDLE) {
            startAutoShot();
        }
        lastShoot = shoot;
        lastTip = tip;
        lastReset = reset;

        updateOdometry();

        if (autoState == AutoState.IDLE) {
            driveTeleOp();
        } else {
            runAutoShot();
        }

        telemetry.addData("Pose X (forward, cm)", "%.2f", posXcm);
        telemetry.addData("Pose Y (left, cm)", "%.2f", posYcm);
        telemetry.addData("Heading (deg)", "%.2f", Math.toDegrees(headingRad));
        telemetry.addData("Target cell", audienceCellUp ? "AUDIENCE (-y)" : "REAR (+y)");
        if (autoState != AutoState.IDLE) {
            double dist = Math.hypot(targetXcm - posXcm, targetYcm - posYcm);
            telemetry.addData("Auto", "%s -> cell dist %.1f cm", autoState, dist);
        } else {
            telemetry.addData("Auto", "IDLE (B = shoot at nest)");
        }
        telemetry.addData("Launcher", "%.0f / %.0f ticks/s", launcher.getVelocity(), LAUNCHER_VELOCITY);
        telemetry.addLine();
        telemetry.addData("Pinpoint X/Y enc", "%d / %d", pinpoint.getEncoderX(), pinpoint.getEncoderY());
        telemetry.addData("Pinpoint status", "%s", pinpoint.getDeviceStatus());
        telemetry.addLine("B = shoot all balls | A = hive tip | Y = reset pose");
        telemetry.update();
    }

    private void updateOdometry() {
        pinpoint.update();
        posXcm = pinpoint.getPosX(DistanceUnit.CM);
        posYcm = pinpoint.getPosY(DistanceUnit.CM);
        headingRad = pinpoint.getHeading(AngleUnit.RADIANS);
    }

    private void driveTeleOp() {
        double forward = -gamepad1.left_stick_y; // stick up = forward
        double strafe = gamepad1.left_stick_x;    // right positive
        double rotate = gamepad1.right_stick_x;   // right positive (clockwise)

        driveRobotRelative(forward, strafe, rotate);
    }

    private void driveRobotRelative(double forward, double strafeRight, double rotateCw) {
        double fl = forward + strafeRight + rotateCw;
        double fr = forward - strafeRight - rotateCw;
        double bl = forward - strafeRight + rotateCw;
        double br = forward + strafeRight - rotateCw;

        double max = Math.max(1.0, Math.max(Math.abs(fl),
                Math.max(Math.abs(fr), Math.max(Math.abs(bl), Math.abs(br)))));

        frontLeft.setPower(fl / max);
        frontRight.setPower(fr / max);
        backLeft.setPower(bl / max);
        backRight.setPower(br / max);
    }

    // ---------------- Auto shoot routine ----------------
    private void startAutoShot() {
        // Hive opening in field coordinates (cm).
        double hiveX = (ALLIANCE_IS_RED ? -1.0 : 1.0) * HIVE_PIVOT_X_CM;
        double cellY = (audienceCellUp ? -1.0 : 1.0) * CELL_OPENING_Y_CM;

        // Field -> Pinpoint frame. Reset is assumed at the robot 1 start spot facing
        // the hive: red faces +x (left = +y), blue faces -x (left = -y).
        if (ALLIANCE_IS_RED) {
            targetXcm = hiveX + START_X_CM;
            targetYcm = cellY - START_Y_CM;
        } else {
            targetXcm = START_X_CM - hiveX;
            targetYcm = START_Y_CM - cellY;
        }

        autoTimer.reset();
        double dist = Math.hypot(targetXcm - posXcm, targetYcm - posYcm);
        autoState = dist > SHOOT_RANGE_CM ? AutoState.DRIVE : AutoState.AIM;
    }

    private void runAutoShot() {
        double dx = targetXcm - posXcm;
        double dy = targetYcm - posYcm;
        double dist = Math.hypot(dx, dy);
        double desiredHeading = Math.atan2(dy, dx); // CCW positive, Y is left-positive
        double headingError = angleWrap(desiredHeading - headingRad);

        switch (autoState) {
            case DRIVE:
                if (dist <= SHOOT_RANGE_CM) {
                    stopDrivetrain();
                    autoState = AutoState.AIM;
                    autoTimer.reset();
                } else if (autoTimer.seconds() > DRIVE_TIMEOUT_S) {
                    finishAuto();
                } else if (Math.abs(headingError) > Math.toRadians(20.0)) {
                    // Turn first, then drive.
                    driveRobotRelative(0, 0, clampTurn(-TURN_KP * headingError));
                } else {
                    driveRobotRelative(DRIVE_POWER, 0, clampTurn(-TURN_KP * headingError));
                }
                break;

            case AIM:
                stopDrivetrain();
                if (Math.abs(headingError) < AIM_TOLERANCE_RAD) {
                    autoState = AutoState.SPINUP;
                    autoTimer.reset();
                } else if (autoTimer.seconds() > AIM_TIMEOUT_S) {
                    finishAuto();
                } else {
                    driveRobotRelative(0, 0, clampTurn(-TURN_KP * headingError));
                }
                break;

            case SPINUP:
                stopDrivetrain();
                launcher.setVelocity(LAUNCHER_VELOCITY);
                if (Math.abs(launcher.getVelocity() - LAUNCHER_VELOCITY) < LAUNCHER_TOLERANCE) {
                    autoState = AutoState.FEED;
                    autoTimer.reset();
                } else if (autoTimer.seconds() > SPINUP_TIMEOUT_S) {
                    finishAuto();
                }
                break;

            case FEED:
                stopDrivetrain();
                launcher.setVelocity(LAUNCHER_VELOCITY);
                transfer.setPower(1);
                if (autoTimer.seconds() >= FEED_TIME_S) {
                    finishAuto(); // all balls fed
                }
                break;

            default:
                finishAuto();
                break;
        }
    }

    private double clampTurn(double rotateCw) {
        return Math.max(-0.6, Math.min(0.6, rotateCw));
    }

    private void stopDrivetrain() {
        driveRobotRelative(0, 0, 0);
    }

    private void finishAuto() {
        autoState = AutoState.IDLE;
        stopDrivetrain();
        transfer.setPower(0);
        launcher.setVelocity(0);
    }

    private void resetPose() {
        posXcm = 0.0;
        posYcm = 0.0;
        headingRad = 0.0;
        pinpoint.resetPosAndIMU();
    }

    private static double angleWrap(double radians) {
        while (radians > Math.PI) radians -= 2.0 * Math.PI;
        while (radians < -Math.PI) radians += 2.0 * Math.PI;
        return radians;
    }

    @Override
    public void stop() {
        stopDrivetrain();
        transfer.setPower(0);
        launcher.setVelocity(0);
    }
}
