# Auto strategy: what the sim says (Dec 9)

## Auto V2 (Dec 10): the auto in this repo now

"Zebros Auto V2 RED" and "Zebros Auto V2 BLUE" replace the earlier "Zebros Auto RED/BLUE". The code is still
in ZebrosAutoBase.java. The earlier version tested further down is in the git history (commit 008dfc9).

1. Drive forward `FORWARD_IN` (8 in) with the drive encoders.
2. Strafe right (BLUE: left) until our HIVE tag shows up in 3 camera frames in a row.
3. Aim the turret and confirm it stays on target for 5 fresh camera frames in a row.
4. Shoot the preloads. Balls only feed while the flywheel is at speed and the aim still holds.
5. Park: strafe back the same distance (encoders), then drive forward `PARK_FORWARD_IN` (18 in).
   The turret swings back to straight ahead on the way.

It never shoots without a confirmed aim, and it parks even if it didn't shoot. At `PARK_BY_SEC` (23 s)
it stops whatever it's doing and goes to park.

**Encoders.** Every drive move is measured in inches with the drive motor encoders. If they don't count
(wire unplugged), the auto notices after 0.4 s and uses timed moves for the rest of the match.
With no turret, the robot turns back to where it was pointing before it parks (IMU, encoders, or time).

**3D aim is on** (`USE_3D_AIM`, with `CAM_PITCH_DEG = 30` and `CAM_FWD_IN = 5`). Measure the real camera
tilt and how far the lens sits in front of the turret's center, and put those in.

**Don't drive too far forward.** The tags are up high. In the sim, 10 in forward put the tag right at
the top edge of the camera view, and about 4% of runs never saw it. 8 in fixed that.

400 runs each, with the same random real-robot errors as below:

| Setup | Avg AUTO points | TIP | PARK | Done by (95%) |
|---|---|---|---|---|
| **RED** (encoders, 3D aim) | **27.9** | **100%** | **100%** | 11.3 s |
| BLUE | 28.0 | 100% | 100% | 11.3 s |
| Encoders off (timed moves) | 27.7 | 98% | 100% | 10.7 s |
| Encoders unplugged (auto falls back to time) | 27.7 | 98% | 100% | 10.7 s |
| Rough field, encoders | 27.6 | 98% | 100% | 11.6 s |
| Rough field, timed moves | 26.7 | 94% | 98% | 11.0 s |
| Rough field, encoders + IMU | 28.0 | 100% | 100% | 11.5 s |
| No turret (robot turns to aim) | 28.0 | 100% | 100% | 12.9 s |
| 40% bad camera frames | 27.8 | 99% | 100% | 12.4 s |
| Plain tx aim like TeleOp (`USE_3D_AIM = false`) | 21.0 | 65% | 100% | 11.3 s |

No run crashed or launched a ball outside the shoot step. On the rough field, timed moves touched the HIVE
base in 56 of 400 runs. With encoders it was 1. A backwards turret still misses every shot, so check
`TURRET_SIGN` by eye.

The rest of this file is about the earlier version (commit 008dfc9).

## Earlier version (with strafe back and park)

We don't have odometry. All we have is the Limelight (AprilTags), the turret encoder, the IMU in the
Control Hub, and maybe the drive motor encoders. So I ran the simple auto in the sim with every option
on and off, 400 runs each, to see what actually gets points.

**AUTO points:** a HIVE TIP is 20, LEAVE is 3, PARK is 5. So one robot alone can get 28 with one TIP.
The up CELL starts with 3 NECTAR, so about 3 of our 4 preloads should tip it.

## How the sim scores a run

- **TIP:** at least 3 of the 4 preloads land within 5 in of the middle of the CELL, with the flywheel
  within 7% of target and the robot sitting still.
- **PARK:** the robot ends within 9 in of where a perfect run ends.
- **LEAVE:** the robot ends at least 12 in from where it started.

Each run gets random real-robot errors: battery and carpet speed (±10%), strafing faster one way than
the other (±8%), twisting while strafing, the battery sagging after shooting (up to 8%), the turret not
exactly straight at INIT (±2.5°), the camera mounted a little crooked (±1.5°), and up to 20% bad camera
frames.

## Results

| Setup | Avg AUTO points | TIP | PARK | Done by |
|---|---|---|---|---|
| **Our plan as written** (stop when the tag is first seen) | 23.9 | 79% | 100% | 9.2 s |
| + turret homing sensor | 26.1 | 90% | 100% | 9.2 s |
| + IMU | 23.7 | 79% | 100% | 9.1 s |
| + drive encoders | 23.9 | 79% | 100% | 9.3 s |
| **`STOP_WHEN_CENTERED = true`** | **28.0** | **100%** | 100% | 10.7 s |
| `AIM_FROM_3D = true` (numbers measured right) | 27.8 | 99% | 100% | 9.2 s |
| `AIM_FROM_3D = true` but pitch off by 5° | 26.4 | 92% | 100% | 9.2 s |
| Centered + 3D aim | 28.0 | 100% | 100% | 10.7 s |
| Everything on | 28.0 | 100% | 100% | 11.0 s |

**Rough field** (more twist, ±20% uneven strafing, up to 15% battery sag):

| Setup | Avg AUTO points | TIP | PARK |
|---|---|---|---|
| Our plan as written | 23.7 | 79% | 100% |
| Centered | 27.1 | 100% | 84% |
| Centered + IMU + encoders | 27.9 | 100% | 98% |
| 3D aim + IMU + encoders | 27.8 | 99% | 100% |

## Why our plan misses 1 in 5 TIPs

It's the aim, not the driving. When the robot stops the moment it first sees the tag, the tag is at the
edge of the camera picture. Two things go wrong there:

1. **The camera is tilted up.** Its left/right angle (tx) gets less accurate toward the edge of the
   picture. At about 28° it was about 3° off.
2. **Only part of the 4-tag sticker is in view.** The code aims at the average of the tags it can see,
   so it leans toward that side.

Add a turret that's 2° off at INIT and a lot of shots land more than 5 in from the middle.

## What to change (best first)

1. **Set `STOP_WHEN_CENTERED = true`.** No measuring needed. The robot keeps strafing until the tag is
   within 8° of the middle of the picture, so the whole sticker is in view. Costs about 1.5 s.
2. **Check `TURRET_SIGN` by eye.** In the sim a backwards turret got 0 TIPs, and nothing in the code
   can tell it's backwards.
3. **Add a turret homing switch** (REV magnetic limit switch at turret center). Even with our plan as
   written it took TIPs from 79% to 90%.
4. **If the drive encoder wires are plugged in, turn on `USE_DRIVE_ENCODERS`.** It matters most with the
   longer centered strafe on a rough field (PARK 84% to 98%). Measure `PARK_FORWARD_IN` on the field.
5. **`AIM_FROM_3D`** is the other way to fix the aim, without the extra strafe. You have to measure the
   camera tilt and where the lens sits compared to the turret's spin center. Being 5° off on the tilt
   costs about 7% of TIPs.
6. **IMU alone didn't change much** in the sim. It helps together with encoders on a rough field.
   Check the hub direction on the INIT screen before turning it on.
7. **Make `STRAFE_MAX_SEC` long enough** to reach the spot where the tag shows up. Starting 15 in
   farther left with 3 s, 54 of 400 runs never saw the tag. 5 s fixed it.

Already fixed in the code: with no turret, the robot turns to aim, and the old smallest turn power
(0.07) was too weak to move some robots. Aiming timed out in 64 of 400 runs. It's 0.10 now, and all
runs shoot.

Things that didn't hurt: BLUE (same as RED), 40% bad camera frames, starting against the wall.

## Getting more than 28

The only way to score more in AUTO is a **second TIP** (+20). That needs about 8 balls in the empty CELL.
After TIP 1 there's only 1 of our preloads in it.

- **With our partner:** if the partner shoots its 4 preloads into our HIVE after our TIP, that's
  1 + 4 = 5. One reload of 4 makes 9, which should TIP. That's up to 48 points.
- **Alone:** we'd need two reloads (1 + 4 + 4 = 9).
- **Time:** the old auto's reload cycle took about 9.5 s in the sim. The simple auto is done by about
  11 s, so one reload fits easily (about 21 s total). Two reloads would be right at 30 s, too tight.
- **Without odometry,** use the tag strafe again after each pickup. Strafing until the tag is centered
  puts the robot back in a known spot every cycle, so timing errors don't add up.
- **Watch out:** the old placeholder pickup path hit the HIVE base in 41% of sim runs. Also, crossing
  the center line in AUTO can be a major foul.

## What the sim can't tell you

The start spot, tag height and camera range are guesses, so drive times and distances have to be
tuned on the real field. The sim's ball pickup is too easy, so don't trust it for reload plans.
