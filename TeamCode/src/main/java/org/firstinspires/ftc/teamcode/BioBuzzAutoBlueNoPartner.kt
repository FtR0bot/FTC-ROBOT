package org.firstinspires.ftc.teamcode

import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import org.firstinspires.ftc.teamcode.subsystems.*

/**
 * Blue Alliance Autonomous - Solo / No Auto Partner Routine
 *
 * All field distances measured directly in Centimeters (cm):
 * - 1 FTC Field Tile = 61.0 cm x 61.0 cm
 * - Reverse 4 tiles (D6 -> D2): 244.0 cm backward (4 legs x -61.0 cm)
 * - Park (D2 -> Parking Zone): 61.0 cm forward
 */
@Autonomous(name = "Blue Side - Solo (No Auto Partner)", group = "Blue Alliance")
class bBioBuzzAutoBlueNoPartner : LinearOpMode() {

    companion object {
        // Exact tile distances in centimeters
        const val SINGLE_TILE_CM = 61.0 // 1 Tile = 61.0 cm
        const val REVERSE_TOTAL_CM = 244.0 // 4 Tiles = 244.0 cm
        const val PARK_TOTAL_CM = 61.0 // 1 Tile = 61.0 cm

        // Calibration scale factor for encoder precision
        const val DISTANCE_SCALE = 0.12

        // Shooting parameters
        const val SHOOT_RPM = 3200.0
        const val SHOOT_SECONDS = 5.0

        // Driving powers
        const val DRIVE_POWER = 0.4
        const val TURN_POWER = 0.6
    }

    override fun runOpMode() {
        val drivetrain = Drivetrain(hardwareMap)
        val intake = IntakeSubsystem(hardwareMap)
        val launcher = LauncherSubsystem(hardwareMap)
        val windmill = WindmillSubsystem(hardwareMap)

        val auto = AutoSubsystem(
            hardwareMap = hardwareMap,
            drivetrain = drivetrain,
            intake = intake,
            launcher = launcher,
            windmill = windmill
        )

        // Set calibration scale factor in AutoSubsystem
        auto.distanceScale = DISTANCE_SCALE

        // =========================================================================
        // ROUTINE SEQUENCE IN CENTIMETERS (cm)
        // =========================================================================

        // 1. Shoot pre-loaded elements at 3200 RPM for 5 seconds
        auto.launchForSeconds(durationSec = SHOOT_SECONDS, targetRpm = SHOOT_RPM)

        // 2. Reverse 244.0 cm total (4 tiles: D6 -> D2) in 4 legs of -61.0 cm each
        repeat(4) {
            auto.driveCm(cm = -SINGLE_TILE_CM, power = DRIVE_POWER, timeoutSec = 4.0)
        }

        // 3. Turn right 90 degrees (CW)
        auto.turnDegrees(degrees = -90.0, maxPower = TURN_POWER, timeoutSec = 5.0)

        // 4. Drive forward 61.0 cm into the parking zone
        auto.driveCm(cm = PARK_TOTAL_CM, power = DRIVE_POWER, timeoutSec = 4.0)

        // =========================================================================

        val batteryVoltage = hardwareMap.voltageSensor.firstOrNull()?.voltage ?: 12.0

        telemetry.addData("Alliance", "BLUE SIDE - Solo (No Partner)")
        telemetry.addData("Reverse Total", "%.1f cm (4 x 61cm)", REVERSE_TOTAL_CM)
        telemetry.addData("Park Total", "%.1f cm (61cm)", PARK_TOTAL_CM)
        telemetry.addData("Shooting Speed", "%.0f RPM", SHOOT_RPM)
        telemetry.addData("Status", "Initialized & Ready")
        telemetry.update()

        waitForStart()

        auto.start(runtime)

        while (opModeIsActive() && !auto.isFinished) {
            val status = auto.update(runtime, batteryVoltage)

            telemetry.addData("Auto Progress", status)
            telemetry.addData("Left Encoder", drivetrain.leftEncoder)
            telemetry.addData("Right Encoder", drivetrain.rightEncoder)
            telemetry.addData("Heading Angle", "%.1f°", auto.currentHeading)
            telemetry.update()
        }

        auto.stop()
        telemetry.addData("Status", "Blue Solo Autonomous Complete!")
        telemetry.update()
    }
}
