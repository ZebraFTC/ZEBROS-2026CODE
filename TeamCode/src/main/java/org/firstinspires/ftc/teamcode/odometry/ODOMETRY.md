# Odometry skeleton (Dec 15)

This folder is the start of odometry for our robot. Nothing in TeleOp uses it, and the competition auto
(Zebros Auto V4) only shows its numbers on the Driver Station. The odometry auto is a separate OpMode:
"Zebros Odo Auto (skeleton) RED/BLUE".

## How it fits together

```
 drive encoders + IMU ──► MecanumEncoderLocalizer ─┐
 Pinpoint + pods (later) ► PinpointLocalizer ──────┼─► FusedLocalizer ─► pose (x, y, heading)
 Limelight MegaTag2 ────► LimelightPose (OFF) ─────┘          │
                                                              ├─► DriveToPose  (drive to a spot)
                                                              ├─► PoseAimer    (turret angle / heading / RPM)
                                                              └─► the auto     (ZebrosOdoAutoBase)
```

| File | What it does | Ready? |
|---|---|---|
| `Pose2d` | x, y (inches), heading. Field frame is explained at the top of the file | yes |
| `Localizer` | What every position source looks like, so we can swap hardware | yes |
| `MecanumEncoderLocalizer` | Position from the 4 drive wheel encoders + Control Hub IMU | works, needs calibrating |
| `PinpointLocalizer` | goBILDA Pinpoint + 2 dead-wheel pods | skeleton (no pods yet) |
| `LimelightPose` | Position from the Limelight (MegaTag2) | skeleton, OFF |
| `FusedLocalizer` | Wheel odometry nudged by good Limelight readings | yes (does nothing while LimelightPose is off) |
| `PoseAimer` | From our position: turret angle, which way to face, flywheel RPM | yes, RPM table is a guess |
| `DriveToPose` | Drive to a field spot (P control, mecanum) | yes |
| `FieldConstants` | Goal, start, shoot and park spots | ALL PLACEHOLDERS |
| `../Mechanisms/HiveTagCamera` | Finds our CELL in the camera (used for the camera trim) | yes |
| `../ZebrosOdometryTest` | Test OpMode to calibrate the encoders and watch the pose | yes |

## Aiming from the pose

```
turret angle = wrap( atan2(goalY - turretY, goalX - turretX) - robot heading )
```

Positive = turret turns right. Limits are +/-60 deg (5 deg inside the hard stops). If the turret can't reach,
`PoseAimer` says so and gives the heading the robot should turn to instead.

The odometry auto aims from the pose first, then if it sees our HIVE tag it centers it with small turns
(camera trim), and resets the odometry heading to "facing the goal". That fixes a robot that was set down a few
degrees crooked. In the sim that took the HARD case from 61% to 94% TIP. Only do the heading reset before the HIVE
tips, because the tags ride on the CELLs and move when it tips.

## To make it real (in order)

1. Run "Zebros Odometry Test". Calibrate `TICKS_PER_IN`, `STRAFE_MULTIPLIER`, `TURN_RADIUS_IN` (steps are in the file).
   Check the IMU orientation (`HUB_LOGO`, `HUB_USB`). If they're wrong, the localizer notices and ignores the IMU.
2. Measure the real field and fix every number in `FieldConstants` (goal, start, shoot, park).
3. Shoot from 3-4 distances and fill in `PoseAimer.RPM_TABLE`.
4. Measure where the turret pivot is on the robot (`PoseAimer.TURRET_FWD_IN / TURRET_LEFT_IN`).
5. Run the odometry auto on the field. Watch "Pose" on the Driver Station.
6. Later: dead-wheel pods + Pinpoint (`PinpointLocalizer`), then Limelight corrections (`LimelightPose`, only with
   tags that don't move).

## Sim results (400 runs each, same seeds as the V4 tests)

See `sim/STRATEGY.md`. Short version: the skeleton scores like V4 when the drive encoders work, because pose aim
plus the camera trim lands the shots. It can't work if the drive encoders die (V4 can, it falls back to time).
