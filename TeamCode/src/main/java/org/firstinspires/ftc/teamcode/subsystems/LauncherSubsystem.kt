package org.firstinspires.ftc.teamcode.subsystems

import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.PIDFCoefficients

class LauncherSubsystem(hardwareMap: HardwareMap) {

    private val launcherMotor: DcMotorEx = hardwareMap.get(DcMotorEx::class.java, "launcher")

    var targetVelocity: Double = 0.0
        private set

    var feedRate: Double = 0.0
        private set

    companion object {
        const val TICKS_PER_REV = 28.0
        const val SPINUP_DELAY_SEC = 0.6 // 0.6s flywheel spin-up delay for maximum launch power
    }

    init {
        launcherMotor.mode = DcMotor.RunMode.RUN_USING_ENCODER
        launcherMotor.setPIDFCoefficients(
            DcMotor.RunMode.RUN_USING_ENCODER,
            PIDFCoefficients(40.0, 0.0, 0.0, 12.5)
        )
    }

    fun setTargetRpm(rpm: Double) {
        targetVelocity = rpm
    }

    fun adjustTarget(deltaRpm: Double) {
        targetVelocity += deltaRpm
    }

    fun update(
        enabled: Boolean,
        batteryVoltage: Double,
        stepElapsedSec: Double = 1.0
    ): Double {
        if (enabled && targetVelocity > 0) {
            val targetTicksPerSec = (targetVelocity / 60.0) * TICKS_PER_REV
            launcherMotor.velocity = targetTicksPerSec

            // Wait 0.6s for flywheel to reach full velocity before feeding elements
            if (stepElapsedSec >= SPINUP_DELAY_SEC) {
                feedRate = 1.0
                return 0.5
            } else {
                feedRate = 0.0
            }
        } else {
            launcherMotor.velocity = 0.0
            feedRate = 0.0
        }
        return 0.0
    }

    fun stop() {
        targetVelocity = 0.0
        update(false, 12.0, 0.0)
    }
}
