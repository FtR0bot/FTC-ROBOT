package org.firstinspires.ftc.teamcode.subsystems

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.IMU
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.sin

// Mecanum drive, rollers in an X pattern (viewed from above).
// Wiring (top of the top view = robot front), set in the Driver Station robot config:
// Port mapping below must be verified against the DS robot config.
//   Control Hub   port 0 = back_left, port 1 = back_right, port 2 = front_right, port 3 = launcher
//   Expansion Hub port 0 = front_left,   port 1 = intake
class Drivetrain(hardwareMap: HardwareMap) {
    private val frontLeft: DcMotor = hardwareMap.get(DcMotor::class.java, "front_left")
    private val backLeft: DcMotor = hardwareMap.get(DcMotor::class.java, "back_left")
    private val frontRight: DcMotor = hardwareMap.get(DcMotor::class.java, "front_right")
    private val backRight: DcMotor = hardwareMap.get(DcMotor::class.java, "back_right")
    private val motors = listOf(frontLeft, backLeft, frontRight, backRight)
    private val imu: IMU = hardwareMap.get(IMU::class.java, "imu")

    // Field centric: stick up = away from the driver, no matter which way the robot faces.
    // Robot (driver) centric: stick up = robot's front.
    var fieldCentric = false
        private set

    private val stickDeadband = 0.01
    private val slowModeScale = 0.35
    // >1 makes partial right-stick turns faster; 1.5 = full turn power at 2/3 stick.
    private val turnGain = 1.5
    // Mecanum strafes slower than it drives forward (roller slip); boost strafe so diagonals go where you point.
    private val strafeCorrection = 1.1
    // IMU heading is a loop or two old by the time the wheels react; predict ahead so fast spins don't drift.
    private val headingLookaheadSec = 0.03

    private val forwardLimiter = SlewRateLimiter(8.0, 16.0)
    private val strafeLimiter = SlewRateLimiter(8.0, 8.0)

    var frontLeftPower: Double = 0.0
        private set
    var backLeftPower: Double = 0.0
        private set
    var frontRightPower: Double = 0.0
        private set
    var backRightPower: Double = 0.0
        private set

    // Side averages so the tank-style auto code keeps working.
    val leftPower: Double
        get() = (frontLeftPower + backLeftPower) / 2.0
    val rightPower: Double
        get() = (frontRightPower + backRightPower) / 2.0

    val leftEncoder: Int
        get() = (frontLeft.currentPosition + backLeft.currentPosition) / 2

    val rightEncoder: Int
        get() = (frontRight.currentPosition + backRight.currentPosition) / 2

    init {
        // Flip these if a wheel spins backwards when you push the stick forward.
        frontLeft.direction = DcMotorSimple.Direction.REVERSE
        backLeft.direction = DcMotorSimple.Direction.REVERSE
        frontRight.direction = DcMotorSimple.Direction.FORWARD
        backRight.direction = DcMotorSimple.Direction.FORWARD

        motors.forEach { it.zeroPowerBehavior = ZeroPowerBehavior.BRAKE }

        // Same mounting AutoSubsystem uses; change both if the hub sits differently on the mecanum base.
        imu.initialize(
            IMU.Parameters(
                RevHubOrientationOnRobot(
                    RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                    RevHubOrientationOnRobot.UsbFacingDirection.UP
                )
            )
        )
        imu.resetYaw()
    }

    // Positive = robot turned left (counter-clockwise from above).
    val headingRadians: Double
        get() = imu.robotYawPitchRollAngles.getYaw(AngleUnit.RADIANS)

    // Positive = turning left, rad/s.
    val headingRateRadPerSec: Double
        get() = imu.getRobotAngularVelocity(AngleUnit.RADIANS).zRotationRate.toDouble()

    fun toggleFieldCentric() {
        fieldCentric = !fieldCentric
    }

    // Call with the robot's front pointing away from the driver.
    fun resetHeading() {
        imu.resetYaw()
    }

    fun drive(forwardInput: Double, strafeInput: Double, rotateInput: Double, slowMode: Boolean) {
        var forward = forwardLimiter.calculate(applyDeadband(forwardInput))
        var strafe = strafeLimiter.calculate(applyDeadband(strafeInput))
        var rotate = (applyDeadband(rotateInput) * turnGain).coerceIn(-1.0, 1.0)

        if (fieldCentric) {
            // Rotate the stick vector by -heading to turn field directions into robot directions (gm0 field centric).
            val h = -(headingRadians + headingRateRadPerSec * headingLookaheadSec)
            val robotStrafe = strafe * cos(h) - forward * sin(h)
            val robotForward = strafe * sin(h) + forward * cos(h)
            strafe = robotStrafe
            forward = robotForward
        }
        strafe *= strafeCorrection

        if (slowMode) {
            forward *= slowModeScale
            strafe *= slowModeScale
            rotate *= slowModeScale
        }

        // Share wheel power between driving and turning instead of letting turning starve driving,
        // so you keep moving toward your target while spinning to aim.
        val denominator = max(abs(forward) + abs(strafe) + abs(rotate), 1.0)
        forward /= denominator
        strafe /= denominator
        rotate /= denominator

        setMecanumPowers(
            forward + strafe + rotate,
            forward - strafe + rotate,
            forward - strafe - rotate,
            forward + strafe - rotate
        )
    }

    // Autonomous drive: no deadband, slew limiting or slow mode. turnCcw > 0 turns counter-clockwise.
    fun driveRobotRelative(forward: Double, strafeRight: Double, turnCcw: Double) {
        val rotate = -turnCcw
        setMecanumPowers(
            forward + strafeRight + rotate,
            forward - strafeRight + rotate,
            forward - strafeRight - rotate,
            forward + strafeRight - rotate
        )
    }

    // FL, BL, FR, BR — same order as setMecanumPowers.
    val wheelTicks: IntArray
        get() = intArrayOf(frontLeft.currentPosition, backLeft.currentPosition, frontRight.currentPosition, backRight.currentPosition)

    fun setRawPowers(left: Double, right: Double) {
        setMecanumPowers(left, left, right, right)
    }

    private fun setMecanumPowers(fl: Double, bl: Double, fr: Double, br: Double) {
        // Scale down together instead of clamping, so the drive direction stays correct.
        val scale = max(1.0, maxOf(abs(fl), abs(bl), abs(fr), abs(br)))
        frontLeftPower = fl / scale
        backLeftPower = bl / scale
        frontRightPower = fr / scale
        backRightPower = br / scale

        frontLeft.power = frontLeftPower
        backLeft.power = backLeftPower
        frontRight.power = frontRightPower
        backRight.power = backRightPower
    }

    fun resetEncoders() {
        motors.forEach { it.mode = DcMotor.RunMode.STOP_AND_RESET_ENCODER }
        motors.forEach { it.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER }
    }

    private fun applyDeadband(value: Double): Double {
        return if (abs(value) < stickDeadband) 0.0 else value
    }

    fun sendTelemetry(telemetry: Telemetry) {
        telemetry.addData("Drive mode", if (fieldCentric) "FIELD centric" else "ROBOT centric")
        telemetry.addData("Heading", "%.1f° (turn left by hand -> goes UP)", Math.toDegrees(headingRadians))
        telemetry.addData("Front", "FL (%.2f), FR (%.2f)", frontLeftPower, frontRightPower)
        telemetry.addData("Back", "BL (%.2f), BR (%.2f)", backLeftPower, backRightPower)
        telemetry.addData(
            "Encoders", "FL: %d FR: %d BL: %d BR: %d",
            frontLeft.currentPosition, frontRight.currentPosition,
            backLeft.currentPosition, backRight.currentPosition
        )
        telemetry.addLine()
    }
}
