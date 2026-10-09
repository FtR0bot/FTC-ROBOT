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
        const val MIN_LAUNCH_RPM = 1250.0
    }

    init {
        launcherMotor.mode = DcMotor.RunMode.RUN_USING_ENCODER
        launcherMotor.setPIDFCoefficients(
            DcMotor.RunMode.RUN_USING_ENCODER,
            PIDFCoefficients(40.0, 0.0, 0.0, 12.5)
        )
    }

    fun adjustTarget(deltaRpm: Double) {
        targetVelocity += deltaRpm
    }

    fun update(
        enabled: Boolean,
        batteryVoltage: Double,
        paddleAngle: Double = 0.0,
        isFeeding: Boolean = false
    ): Double {
        if (enabled && targetVelocity > 0) {
            val targetTicksPerSec = (targetVelocity / 60.0) * TICKS_PER_REV
            launcherMotor.velocity = targetTicksPerSec

            val currentRpm = (launcherMotor.velocity / TICKS_PER_REV) * 60.0
            if (currentRpm >= MIN_LAUNCH_RPM) {
                feedRate = 1.0
                return 0.5
            }
        } else {
            launcherMotor.velocity = 0.0
            feedRate = 0.0
        }
        return 0.0
    }

    fun stop() {
        update(false, 12.0)
    }
}
