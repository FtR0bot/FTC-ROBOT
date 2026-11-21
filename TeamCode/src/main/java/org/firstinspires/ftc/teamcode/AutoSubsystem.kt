package org.firstinspires.ftc.teamcode

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.IMU
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit
import org.firstinspires.ftc.teamcode.subsystems.*
import kotlin.math.abs
import kotlin.math.sign

data class AutoStep(
    val type: Type,
    val targetLeftTicks: Int = 0,
    val targetRightTicks: Int = 0,
    val targetHeadingDegrees: Double = 0.0,
    val power: Double = 0.0,
    val targetRpm: Double = 0.0,
    val durationSec: Double = 0.0,
    val timeoutSec: Double = 5.0
) {
    enum class Type { DRIVE_TICKS, TURN_IMU, LAUNCH, INTAKE, WAIT }
}

class AutoSubsystem(
    hardwareMap: HardwareMap,
    private val drivetrain: Drivetrain,
    private val intake: IntakeSubsystem,
    private val launcher: LauncherSubsystem,
    private val windmill: WindmillSubsystem,
    private var logoDirection: RevHubOrientationOnRobot.LogoFacingDirection = RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
    private var usbDirection: RevHubOrientationOnRobot.UsbFacingDirection = RevHubOrientationOnRobot.UsbFacingDirection.UP
) {
    companion object {
        // Starting tuning values; verify on the actual robot at low power.
        const val DRIVE_TOLERANCE_TICKS = 20
        const val DRIVE_KP = 0.002
        const val DRIVE_MIN_POWER = 0.10
        const val TURN_TOLERANCE_DEGREES = 2.0
        const val TURN_KP = 0.015
        const val TURN_MIN_POWER = 0.08
        const val SETTLE_SECONDS = 0.15
        const val TICKS_PER_REV = 537.7 // GoBILDA 312 RPM (19.2:1 ratio) motor encoder resolution
        const val WHEEL_DIAMETER_CM = 9.6 // 96mm wheels
        const val TICKS_PER_CM = TICKS_PER_REV / (Math.PI * WHEEL_DIAMETER_CM) // ~17.83 ticks/cm
        const val TICKS_PER_INCH = TICKS_PER_CM * 2.54 // ~45.3 ticks/inch
    }

    private var imu: IMU = hardwareMap.get(IMU::class.java, "imu")
    private val steps = mutableListOf<AutoStep>()
    private var currentStepIndex = 0
    private var stepStartTime = 0.0
    private var startLeftTicks = 0
    private var startRightTicks = 0
    private var startHeading = 0.0
    private var settledSince: Double? = null
    var fault: String? = null
        private set

    init {
        initImu()
    }

    fun setImuOrientation(logo: RevHubOrientationOnRobot.LogoFacingDirection, usb: RevHubOrientationOnRobot.UsbFacingDirection) {
        logoDirection = logo
        usbDirection = usb
        initImu()
    }

    private fun initImu() {
        val parameters = IMU.Parameters(RevHubOrientationOnRobot(logoDirection, usbDirection))
        check(imu.initialize(parameters)) { "IMU initialization failed; check Hub configuration" }
    }

    val currentHeading: Double
        get() {
            try {
                val heading = imu.robotYawPitchRollAngles.getYaw(AngleUnit.DEGREES)
                check(heading.isFinite()) { "IMU returned an invalid heading" }
                return heading
            } catch (e: Exception) {
                stop()
                throw IllegalStateException("IMU heading unavailable; autonomous stopped", e)
            }
        }

    val isFinished: Boolean
        get() = currentStepIndex >= steps.size

    val stepCount: Int
        get() = steps.size

    fun clear() {
        steps.clear()
        currentStepIndex = 0
        fault = null
    }

    fun driveCm(cm: Double, power: Double = 0.5, timeoutSec: Double = 5.0) {
        val ticks = (cm * TICKS_PER_CM).toInt()
        steps.add(AutoStep(AutoStep.Type.DRIVE_TICKS, targetLeftTicks = ticks, targetRightTicks = ticks, power = power, timeoutSec = timeoutSec))
    }

    fun driveInches(inches: Double, power: Double = 0.5, timeoutSec: Double = 5.0) {
        driveCm(inches * 2.54, power, timeoutSec)
    }

    fun turnDegrees(degrees: Double, maxPower: Double = 0.4, timeoutSec: Double = 3.0) {
        steps.add(AutoStep(AutoStep.Type.TURN_IMU, targetHeadingDegrees = degrees, power = maxPower, timeoutSec = timeoutSec))
    }

    fun launchForSeconds(durationSec: Double, targetRpm: Double = 1200.0) {
        steps.add(AutoStep(AutoStep.Type.LAUNCH, durationSec = durationSec, targetRpm = targetRpm))
    }

    fun intakeForSeconds(durationSec: Double, power: Double = 1.0) {
        steps.add(AutoStep(AutoStep.Type.INTAKE, durationSec = durationSec, power = power))
    }

    fun waitSeconds(seconds: Double) {
        steps.add(AutoStep(AutoStep.Type.WAIT, durationSec = seconds))
    }

    fun start(currentTime: Double) {
        drivetrain.resetEncoders()
        imu.resetYaw()
        fault = null
        currentStepIndex = 0
        startStep(currentTime)
    }

    private fun startStep(currentTime: Double) {
        settledSince = null
        stepStartTime = currentTime
        startLeftTicks = drivetrain.leftEncoder
        startRightTicks = drivetrain.rightEncoder
        startHeading = currentHeading
    }

    fun update(currentTime: Double, batteryVoltage: Double): String {
        fault?.let {
            stop()
            return "FAULT: $it"
        }
        if (isFinished) {
            drivetrain.setRawPowers(0.0, 0.0)
            intake.update(0.0, 0.0)
            windmill.update(0.0, 0.0)
            return "FINISHED"
        }

        val step = steps[currentStepIndex]
        val stepElapsed = currentTime - stepStartTime

        when (step.type) {
            AutoStep.Type.DRIVE_TICKS -> {
                val currentLeftDelta = drivetrain.leftEncoder - startLeftTicks
                val currentRightDelta = drivetrain.rightEncoder - startRightTicks

                val leftErr = step.targetLeftTicks - currentLeftDelta
                val rightErr = step.targetRightTicks - currentRightDelta

                val leftDone = abs(leftErr) <= DRIVE_TOLERANCE_TICKS
                val rightDone = abs(rightErr) <= DRIVE_TOLERANCE_TICKS

                if (isSettled(leftDone && rightDone, currentTime)) {
                    advanceStep(currentTime)
                } else if (stepElapsed >= step.timeoutSec) {
                    abort("Drive step ${currentStepIndex + 1} timed out: L=$leftErr R=$rightErr ticks")
                } else {
                    // Taper power near the target; stop each wheel inside tolerance.
                    val pL = if (leftDone) 0.0 else correctionPower(leftErr.toDouble(), DRIVE_KP, DRIVE_MIN_POWER, step.power)
                    val pR = if (rightDone) 0.0 else correctionPower(rightErr.toDouble(), DRIVE_KP, DRIVE_MIN_POWER, step.power)
                    drivetrain.setRawPowers(pL, pR)
                }
            }

            AutoStep.Type.TURN_IMU -> {
                // Relative command, absolute target; wrap the final error to the shortest turn.
                val targetHeading = normalizeAngle(startHeading + step.targetHeadingDegrees)
                val error = normalizeAngle(targetHeading - currentHeading)
                val onHeading = abs(error) <= TURN_TOLERANCE_DEGREES

                if (isSettled(onHeading, currentTime)) {
                    advanceStep(currentTime)
                } else if (stepElapsed >= step.timeoutSec) {
                    abort("Turn step ${currentStepIndex + 1} timed out: error=$error degrees")
                } else {
                    val turnPower = if (onHeading) 0.0 else correctionPower(error, TURN_KP, TURN_MIN_POWER, step.power)
                    // Positive yaw is CCW: left backward, right forward.
                    drivetrain.setRawPowers(-turnPower, turnPower)
                }
            }

            AutoStep.Type.LAUNCH -> {
                launcher.adjustTarget(step.targetRpm - launcher.targetVelocity)
                val feedAssist = launcher.update(true, batteryVoltage, windmill.paddleAngle, windmill.isFeeding)
                windmill.update(launcher.feedRate, 0.0)
                intake.update(0.0, feedAssist)

                if (stepElapsed >= step.durationSec) {
                    advanceStep(currentTime)
                }
            }

            AutoStep.Type.INTAKE -> {
                drivetrain.setRawPowers(0.0, 0.0)
                intake.update(step.power, 0.0)
                windmill.update(0.0, 0.0)

                if (stepElapsed >= step.durationSec) {
                    advanceStep(currentTime)
                }
            }

            AutoStep.Type.WAIT -> {
                drivetrain.setRawPowers(0.0, 0.0)
                intake.update(0.0, 0.0)
                windmill.update(0.0, 0.0)

                if (stepElapsed >= step.durationSec) {
                    advanceStep(currentTime)
                }
            }
        }

        fault?.let { return "FAULT: $it" }
        return if (isFinished) "FINISHED" else "Step ${currentStepIndex + 1}/${steps.size} (${steps[currentStepIndex].type.name})"
    }

    private fun correctionPower(error: Double, kP: Double, minPower: Double, maxPower: Double): Double {
        val limit = abs(maxPower).coerceIn(0.0, 1.0)
        return sign(error) * (abs(error) * kP).coerceAtLeast(minPower).coerceAtMost(limit)
    }

    private fun isSettled(inTolerance: Boolean, currentTime: Double): Boolean {
        if (!inTolerance) {
            settledSince = null
            return false
        }
        val since = settledSince ?: currentTime.also { settledSince = it }
        return currentTime - since >= SETTLE_SECONDS
    }

    private fun abort(message: String) {
        fault = message
        stop()
    }

    private fun normalizeAngle(angle: Double): Double {
        var a = angle
        while (a > 180) a -= 360
        while (a < -180) a += 360
        return a
    }

    private fun advanceStep(currentTime: Double) {
        stop()
        currentStepIndex++
        startStep(currentTime)
    }

    fun stop() {
        drivetrain.setRawPowers(0.0, 0.0)
        intake.update(0.0, 0.0)
        windmill.update(0.0, 0.0)
    }
}
