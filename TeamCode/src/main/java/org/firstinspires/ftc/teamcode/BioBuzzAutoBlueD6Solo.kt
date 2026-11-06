package org.firstinspires.ftc.teamcode

import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import org.firstinspires.ftc.teamcode.subsystems.*

/**
 * Blue Alliance Autonomous - D6 Solo (partner shows up but runs no auto)
 *
 * Start: tile D6, BLUE side, front pressed against the row-6 perimeter wall,
 * back pointing toward the HIVE, the 4 pre-loaded POLLEN aboard.
 *
 * Routine:
 *  1. LAUNCH all 4 pre-loads for 10 seconds          -> expected: 1 HIVE TIP (20 pts)
 *  2. Drive BACK 4 tiles in one move (D6 -> D2)      -> off the row-6 wall
 *  3. Pivot TURN RIGHT 90 degrees
 *  4. Drive FORWARD 3 tiles and SLAM into the LOADING ZONE -> PARK (5 pts)
 *
 * Scoring note: the slam finishes the auto pressing against the field wall,
 * which forfeits LEAVE (3 pts, assessed at the end of AUTO — manual 10.5.F).
 * Stopping SLAM_OFF_THE_WALL_CM short of the wall earns 3 + 5 = 8 instead of 5.
 * Change STEP4 through those constants to switch strategies.
 *
 * Conventions:
 *  - AutoSubsystem.turnDegrees: positive = counter-clockwise (left),
 *    negative = clockwise (right). Verified against the IMU yaw sign and
 *    Drivetrain's motor directions; if the bench test turns the wrong way,
 *    flip TURN_RIGHT_DEGREES.
 */
@Autonomous(name = "Blue D6 Solo (No Partner Auto)", group = "Blue Alliance")
class BioBuzzAutoBlueD6Solo : LinearOpMode() {

    companion object {
        // ---- Field ----
        const val TILE_CM = 60.96 // 1 FTC tile = 24 in (manual 9.2)

        // ---- Step 1: launch the preload ----
        const val SHOOT_SECONDS = 10.0
        const val SHOOT_RPM = 3200.0 // LauncherSubsystem converts RPM -> ticks/s (28 ticks/rev)

        // ---- Step 2: back 4 tiles (D6 -> D2) ----
        const val BACK_TILES = 4.0
        const val BACK_POWER = 0.4
        const val BACK_TIMEOUT_SEC = 6.0

        // ---- Step 3: pivot turn right 90 ----
        const val TURN_RIGHT_DEGREES = -90.0 // negative = clockwise = right
        const val TURN_POWER = 0.6
        const val TURN_TIMEOUT_SEC = 4.0

        // ---- Step 4: slam forward 3 tiles into the LOADING ZONE ----
        const val FORWARD_TILES = 3.0
        const val FORWARD_POWER = 0.6
        const val SLAM_OVERSHOOT_CM = 12.0 // extra target so it still presses into the wall
        const val SLAM_TIMEOUT_SEC = 3.0

        // Calibration: ticksPerCm = BASE_TICKS_PER_CM * distanceScale.
        // Measure commanded vs actual and set measured/commanded here.
        const val DISTANCE_SCALE = 1.0

        // Guard: never give a step a chance to run into the transition period.
        const val AUTO_STOP_SEC = 27.0
    }

    override fun runOpMode() {
        val drivetrain = Drivetrain(hardwareMap)
        val intake = IntakeSubsystem(hardwareMap)
        val launcher = LauncherSubsystem(hardwareMap)
        val windmill = WindmillSubsystem(hardwareMap)
        val auto = AutoSubsystem(hardwareMap, drivetrain, intake, launcher, windmill)
        auto.distanceScale = DISTANCE_SCALE

        // Everything below is queueing only — nothing moves until START.
        auto.launchForSeconds(SHOOT_SECONDS, SHOOT_RPM)
        auto.driveCm(-BACK_TILES * TILE_CM, BACK_POWER, BACK_TIMEOUT_SEC)
        auto.turnDegrees(TURN_RIGHT_DEGREES, TURN_POWER, TURN_TIMEOUT_SEC)
        auto.driveCm(FORWARD_TILES * TILE_CM + SLAM_OVERSHOOT_CM, FORWARD_POWER, SLAM_TIMEOUT_SEC)

        telemetry.addData("Alliance", "BLUE side, start tile D6 (front on row-6 wall)")
        telemetry.addData("Step 1", "Launch ${SHOOT_SECONDS.toInt()} s @ ${SHOOT_RPM.toInt()} RPM")
        telemetry.addData("Step 2", "Back ${BACK_TILES.toInt()} tiles -> D2")
        telemetry.addData("Step 3", "Turn right 90 degrees")
        telemetry.addData("Step 4", "Forward ${FORWARD_TILES.toInt()} tiles, slam into LOADING ZONE")
        val eta = SHOOT_SECONDS + BACK_TIMEOUT_SEC + TURN_TIMEOUT_SEC + SLAM_TIMEOUT_SEC
        telemetry.addData("Expected", "1 tip (20) + PARK (5), ~${eta.toInt()} s runtime")
        telemetry.update()

        waitForStart()

        val batteryVoltage = hardwareMap.voltageSensor.firstOrNull()?.voltage ?: 12.0
        auto.start(runtime)

        while (opModeIsActive() && !auto.isFinished) {
            if (runtime >= AUTO_STOP_SEC) {
                auto.stop() // guarantee motionless before 0:30 (G403: transition)
                break
            }
            telemetry.addData("Auto", auto.update(runtime, batteryVoltage))
            telemetry.addData("Heading", "${"%.1f".format(auto.currentHeading)} deg (target after turn: -90)")
            telemetry.addData("Encoders", "L ${drivetrain.leftEncoder} / R ${drivetrain.rightEncoder}")
            telemetry.update()
        }
        auto.stop()

        telemetry.addData("Status", if (auto.fault != null) "FAULT: ${auto.fault}" else "Blue D6 solo auto complete")
        telemetry.update()
    }
}
