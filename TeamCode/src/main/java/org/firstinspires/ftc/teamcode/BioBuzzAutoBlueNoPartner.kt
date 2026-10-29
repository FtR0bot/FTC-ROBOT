package org.firstinspires.ftc.teamcode

import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import org.firstinspires.ftc.teamcode.subsystems.*

/**
 * Blue Alliance Autonomous - Solo / No Auto Partner Routine (v3)
 *
 * Start: Tile D6, front on the row 6 wall, back pointing into the field.
 *
 * 1. Shoot all pre-loaded elements at HIGH POWER
 * 2. Reverse 4 tiles (D6 -> D2)
 * 3. Turn right 90 degrees
 * 4. Drive forward into the parking zone
 */
@Autonomous(name = "Blue Side - Solo (No Auto Partner)", group = "Blue Alliance")
class bBioBuzzAutoBlueNoPartner : LinearOpMode() {

    companion object {
        // 1 FTC Tile = 60.96 cm.
        // TILE_SCALE < 1.0 makes the robot drive LESS distance per tile.
        // Calibrate: TILE_SCALE = (distance you wanted) / (distance it really drove)
        const val TILE_SCALE = 0.12
        const val TILE_CM = 60.96 * TILE_SCALE

        const val BACK_TILES = 4.0
        const val PARK_TILES = 1.0

        // Shooting
        const val SHOOT_RPM = 3200.0      // raised again, was 2400
        const val SHOOT_SECONDS = 5.0     // time to empty every ball

        // Driving
        const val DRIVE_POWER = 0.4
        const val TURN_POWER = 0.6        // was 0.4, stronger so the robot actually rotates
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

        // 1. Shoot everything at high power
        auto.launchForSeconds(durationSec = SHOOT_SECONDS, targetRpm = SHOOT_RPM)

        // 2. Reverse 4 tiles in 4 separate 1-tile moves (less error builds up, safer timeouts)
        repeat(BACK_TILES.toInt()) {
            auto.driveCm(cm = -TILE_CM, power = DRIVE_POWER, timeoutSec = 4.0)
        }

        // 3. Turn right 90 degrees
        auto.turnDegrees(degrees = -90.0, maxPower = TURN_POWER, timeoutSec = 5.0)

        // 4. Forward into the parking zone
        auto.driveCm(cm = TILE_CM * PARK_TILES, power = DRIVE_POWER, timeoutSec = 4.0)

        val batteryVoltage = hardwareMap.voltageSensor.firstOrNull()?.voltage ?: 12.0

        telemetry.addData("Alliance", "BLUE SIDE - Solo (No Partner)")
        telemetry.addData("Start Tile", "D6 (Back to hive, Front to wall)")
        telemetry.addData("Shooting Speed", "%.0f RPM (HIGH POWER)", SHOOT_RPM)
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