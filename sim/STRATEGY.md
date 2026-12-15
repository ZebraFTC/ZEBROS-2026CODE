# Auto strategy: what the sim says

## Auto V4 (Dec 15): Claude + ChatGPT

V3 didn't work on the robot, and the team went back to a fixed-ticks auto (`AutoRed`). Two things we found:

1. **V3 has the flap backwards.** TeleOp says gamepad2 A sets the flap to 0 and calls it "Flap Open", B sets 0.3 and
   calls it "Flap Closed". `AutoRed` shoots at 0 too. V3 opens to 0.3 to shoot, so (if TeleOp is right) no ball ever
   reaches the flywheel. The sim now models the flap the TeleOp way (`sim.flapOpenLow=true`), and V3 scores 0%.
2. **V3 only shoots if it finds the tag.** With no camera it scores nothing.

**V4** ("Zebros Auto V4 RED/BLUE", `ZebrosAutoV4Base.java`) is simple on purpose:

1. Drive to a fixed spot with the wheel encoders: the same 100 ticks forward + 500 ticks strafe as `AutoRed`
   (2.4 in + 12 in). The encoders also keep the robot from twisting. Flywheel spins up (ADRC) on the way.
2. Look for our HIVE tag for up to 1 s. Saw it: turn the robot until it's centered for 3 frames.
   Didn't see it: shoot anyway from the known spot (a blind shot still tips about half the time or more).
3. Shoot one ball at a time (`Mechanisms/ShooterFeeder.java`): feed until the flywheel speed dips (a ball went out),
   stop, let it get back to speed, re-aim if the tag drifted, next ball.
4. If no ball comes out at all, it tries the flap the other way once and says "FLAP WAS BACKWARDS" on the Driver
   Station. In the sim that still tips 100% if the flap numbers are swapped (it costs about 1.8 s).
5. Park is OFF until someone measures the park spot (`PARK_ENABLED`).

The turret stays straight (like TeleOp right now). `AIM_WITH_TURRET = true` aims with the turret instead.

### Claude vs ChatGPT

Ishaan had Claude and ChatGPT (6.2 Sol) work on this together. ChatGPT proposed "V4.1": same plan, but 0.55 drive
power with a 0.4 s ramp, wait until the robot is still, 3 frames to trust the tag, slower aim (max 0.25 turn,
1.5 s timeout), flywheel within 3% for 150 ms before each ball, 7% dip = shot, close the flap between balls,
abort if the flywheel doesn't recover in 1.5 s, stop shooting by 22 s. Both are in the code: `PROFILE = "claude"`
(default) or `"chatgpt"`. ChatGPT's own Python model guessed 75% TIP for V4 and 81% for V4.1.

Our sim, same random seeds for every row, 400 runs per cell. Start spot = lined up by hand so the fixed path ends
facing our CELL (`sim.aimStartAtCell=true sim.startX=-52 sim.startY=10`). Cells are TIP rate (avg AUTO points,
5th-percentile points). Points include LEAVE/PARK as the sim scores them, which is a guess, so look at TIP.

| Auto | base | rough | no camera | heavy robot | drive encoders dead | TIP needs 4 | BLUE |
|---|---|---|---|---|---|---|---|
| **V4, Claude timing** | **100%** (26.4, 25) | **100%** (26.4, 25) | **87%** (23.8, 8) | 100% | 100% | 100% | 100% |
| V4, ChatGPT timing | 100% (26.4, 25) | 100% (26.4, 25) | 87% (23.8, 8) | 100% | 100% | 100% | 100% |
| Team `AutoRed` | 0% | 1% | 0% | 0% | 0% | 0% | - |
| V3 as written | 0% | 0% | 0% | 0% | 0% | 0% | 0% |
| V3 if the flap were the other way | 100% | 97% | 0% | 100% | 100% | 100% | 100% |
| Odometry skeleton | 100% | 99% | 99% | 100% | 100% | 100% | 100% |

- **rough** = start placed +/-2 in and +/-5 deg off, 40% bad camera frames, 30-250 ms camera lag, 10% feed jams.
- **heavy robot** = strafing below 0.4 power doesn't move the robot (what the Dec 10 test looked like).
- `AutoRed` misses because of the open-loop flywheel (0.5 power, 1.25 s wait, then a 4 s continuous feed): in the
  sim its shots are 15-30% off speed. That depends on our flywheel model, so treat it as a warning, not a fact.

**HARD** (rough + the shot has to land within 3 in and within 4% speed, slow flywheel tau 0.9-1.4 s, 15-25% speed
lost per ball). This is where the two timings finally differ a little:

| Auto | HARD | HARD, no camera | Done by (p50) | Flywheel error p95 |
|---|---|---|---|---|
| **V4, Claude timing** | **94%** (25.2, 8) | 51% | 3.6 s | 1.1% |
| V4, ChatGPT timing | 94% (25.3, 8) | 50% | 5.0 s | 0.05% |
| V3 if the flap were the other way | 97% | 0% | 5.3 s | 1.5% |
| Odometry skeleton | 94% | 61% | 4.3 s | 0.9% |

What decides it is **aim**, not flywheel speed. Errors are the same for every ball in a run (a crooked start
spot misses all 4), so "TIP needs 4" scores the same as "needs 3". ChatGPT's slower aim gave up on 32 runs
(Claude's: 8); those fell back to a blind shot. Claude's timing finishes 1.5 s sooner, which leaves time for park
or a second cycle later. ChatGPT agreed in round 2: "my tighter flywheel gating adds latency without meaningful
scoring improvement." So V4 defaults to Claude's timing (plus a 0.25 s power ramp, which ChatGPT wanted kept),
and ChatGPT's is one setting away.

**Biggest lever left: start the robot square.** The blind shot is only as good as the start heading.
ChatGPT's suggestion: square the robot against the wall with two contact points at least 12 in apart, or a
removable alignment jig (it says rule G302 allows pre-match alignment tools). Sim, HARD case:

| Start placement | With camera | No camera (blind) |
|---|---|---|
| +/-2 in, +/-5 deg | 94% | 51% |
| +/-1 in, +/-1 deg (squared on the wall / jig) | 96% | 66% |
| +/-2 in, +/-5 deg, 8 in closer to the HIVE | - | 55% |

### ChatGPT round 2 (what changed because of it)

- **LEAVE and PARK** (it checked the TU13 manual): LEAVE = not touching the field wall at the end of AUTO.
  PARK = at least partly inside our LOADING ZONE (about 23 x 11 in, tape counts). V4 already gets LEAVE if the robot
  starts against the wall. PARK stays off until someone measures where the LOADING ZONE is from our shooting spot.
- **Don't reset odometry heading from the CELL tags** (they move when the HIVE tips). The odometry auto now leaves
  `TAG_HEADING_RESET` off and only uses the camera to trim the aim.
- **Check the flap by hand before competition** instead of relying on the auto flipping it. V4 keeps the flip as a
  practice safety net (`FLAP_AUTO_SWAP`), turn it off once the flap is confirmed.
- Ideas for later: aim with the IMU heading (corrected for camera lag) instead of plain tx, and test a HIVE that a
  partner tips while we're shooting (the sim can't do that yet).

### What to check on the robot first

1. INIT screen: "Limelight ok", "Camera sees" lists our tag IDs, wheel ticks count up when you push the robot forward.
2. Flap: if the Driver Station ever says "FLAP WAS BACKWARDS", swap `FLAP_SHOOT` and `FLAP_HOLD`.
3. Strafe direction: RED must strafe RIGHT. If not, `STRAFE_SIGN = -1`.
4. Watch the shooting: "shots N" should count 4. If it counts fewer, lower `DIP_FRAC` (the dip is smaller than 6%).
5. If aimed shots all miss to the same side, change `TX_OFFSET_DEG`.

## Older results (V2/V3)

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


## Commands for the Dec 15 tables

```
bash run_sim.sh          # build
bash matrix.sh           # first table (writes out/<auto>__<scenario>.json, ~3 min)
bash hard.sh             # HARD table
```
