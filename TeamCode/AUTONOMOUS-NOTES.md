# Autonomous notes — BIOBUZZ (2026-27)

Working notes for writing an auto that has to carry the alliance alone
(partner does not run an auto). Rules: BIOBUZZ Competition Manual
(https://ftc-resources.firstinspires.ftc.org/ftc/game/cm-html), sections 9-11.

## 1. Match structure

| Period | Length | Notes |
|---|---|---|
| AUTO | 0:30 | `opModeIsActive()` goes false at 0:30, robot must be motionless |
| Transition | 0:08 | No powered movement (G403). Tips completed here still count as AUTO |
| TELEOP | 2:00 | |

- Manual 10.4 / G403: any powered movement during the transition is a MAJOR
  FOUL if strategic. Finish the auto early and stop the motors.
- Manual 10.5.B: a HIVE TIP that completes before TELEOP starts is scored as
  AUTO. So the last shot can leave the launcher at 0:29.
- Manual 10.5.F: LEAVE and AUTO PARK are assessed at the end of AUTO.

## 2. Points available in AUTO (Table 10-2)

| Action | AUTO | TELEOP |
|---|---|---|
| LEAVE (no longer touching perimeter wall) | 3 | – |
| PARK (partially in LOADING ZONE) | 5 | 5 |
| HIVE TIP | 20 | 20 |

Max from one robot in 30 s: 3 + 5 + 20 (+20 for a second tip if it can reload).

## 3. Starting rules (G304)

A robot must start:
- fully on its own half (red = columns A-C, blue = D-F)
- touching the perimeter wall
- **not** in the LOADING ZONE, not touching a FLOWER
- within the 18 in starting cube (R102/R103)
- in contact with exactly 4 pre-loaded POLLEN
- motionless after INIT

Consequence: LEAVE is "move off the wall" (trivial 3 pts), and PARK is
"be at least partially inside the 23 x 11 in LOADING ZONE". A robot can
satisfy both at once (backed ~2 in off the wall, rear inside the zone) —
that is 8 pts, the per-robot half of the SWARM RP.

## 4. Why "no partner auto" changes the plan

- SWARM RP threshold = 16 combined LEAVE + PARK (Table 10-3). One robot
  maxes at 8. With a stationary partner the RP is unreachable, so do not
  trade hive tips for parking.
- The partner must still select and INIT an OpMode or the match will not
  start (G305). Teams with no auto are told to use the SDK BasicOpMode
  sample plus the Driver Station auto-load feature to queue TELEOP.
- If the partner robot is absent/DISABLED, its 4 POLLEN are placed against
  the wall in the middle of the LOADING ZONE — do not park on top of them.
- If the partner robot is present but idle, it is a static obstacle on its
  starting tile, touching the wall, on the same half of the field.
- G402: entering the opponent's half during AUTO is at best a risky
  strategy and can be a MAJOR FOUL. Keep the whole path on our side.

## 5. Where the big points are

HIVE TIP = 20, and the preload is exactly 4 POLLEN, so the standard auto is
"dump the preload, get 20". Two tips (reload from a FLOWER) doubles it but
costs path time and needs a reliable intake. The goBILDA reference auto
spends 10 s launching, then drives 120 mm backwards — it never parks.

## 6. Robot facts (from this repo)

Hardware, from the live teleop and `subsystems/`:
- 4 mecanum drive motors with encoders, goBILDA 312 RPM (537.7 ticks/rev),
  96 mm wheels -> 17.83 ticks/cm
- Control Hub IMU
- `launcher` = DcMotorEx, RUN_USING_ENCODER, PIDF (40, 0, 0, 12.5),
  1250 ticks/s target / 1200 min, 28 ticks/rev => ~2678 RPM
- `intake` motor + 2 CR servos (`left_intake_servo` reversed on the right)
- `windmill` CR servo (reversed) feeds elements into the launcher
- No camera, no odometry pods, no distance sensor -> dead reckoning only

**Hardware-name split (blocking):** `Mcanum`/`BioBuzz2` use
`front_left, back_left, front_right, back_right`; `Drivetrain.kt` uses
`left_forward, left_backwards, right_forward, right_backwards`. Only one
set can be in the robot config. An auto built on `Drivetrain` will not
find hardware if the DS config still has the old names.

## 7. Existing code worth reusing

- `subsystems/Drivetrain.kt` — field-centric drive, slew limiting, IMU
  heading, `setRawPowers`, `leftEncoder`/`rightEncoder`, `resetEncoders`.
  The best file in the repo and currently unused.
- `AutoSubsystem.kt` (deleted in 1fb6c46, recover with
  `git show 1fb6c46^:...AutoSubsystem.kt`) — step queue:
  `driveCm`, `turnDegrees`, `launchForSeconds`, `intakeForSeconds`,
  `waitSeconds`, per-step timeouts, settle time, relative turns.
  It compiles against the current `Drivetrain` unchanged.
- `BioBuzzAutoBlueNoPartner.kt` (deleted) — the same "no partner" idea:
  start D6, launch 5 s at 3200 RPM, reverse 4 tiles, turn right 90,
  drive into the parking zone.
  **Its `TILE_SCALE = 0.12` is why it never worked** — 4 tiles became 29 cm.
  Correct value is 1.0 (60.96 cm/tile = 1087 ticks).

## 8. Reference implementations

- `FtcRobotController/.../samples/RobotAutoDriveByEncoder_Linear.java` —
  RUN_TO_POSITION + per-move timeout.
- `.../RobotAutoDriveByGyro_Linear.java` — P-control on IMU heading,
  `turnToHeading`, `holdHeading`, drive-straight correction.
- `.../RobotAutoDriveByTime_Linear.java` — no-encoder fallback.
- goBILDA StarterBot auto (same hardware, same game):
  `3200-2627-0003_example-code/Java/StarterBotAuto.java` — enum state
  machine (LAUNCH -> DRIVE -> COMPLETE), `drive()`/`rotate()` by encoder,
  `DRIVE_SPEED 0.5`, `ROTATE_SPEED 0.2`, `TRACK_WIDTH_MM 402`,
  `TICKS_PER_REV 537.7`, `WHEEL_DIAMETER_MM 96`.

## 9. Calibration checklist before the first real auto

1. Push forward on the sticks -> robot goes forward, encoders count up.
2. `driveCm(60.96)` -> robot travels one tile. Record measured/commanded.
3. `turnDegrees(90)` -> IMU reads 90 +/- 2.
4. Launcher: does 1250 ticks/s actually tip the hive from the start tile?
5. Time a full 4-pollen dump (windmill feed rate).
6. Measure the distance from the start tile to the LOADING ZONE.

## 10. Open questions for Alex

1. ~~Alliance/starting tile~~ -> Blue, tile D6 (confirmed Nov 6).
2. ~~DS config names~~ -> `front_left`, `back_left`, `front_right`, `back_right`
   (confirmed Nov 6). `Drivetrain.kt` was updated to match.
3. Partner robot present-but-idle or absent — still unknown; affects the D2
   -> loading-zone leg.
4. Target accepted: 1 tip + back 4 tiles + right 90 + slam 3 tiles forward.
5. Auto implemented in `BioBuzzAutoBlueD6Solo.kt` (Nov 6); bench checklist
   in section 9 still needs to happen, especially the turn sign and
   distance calibration.
