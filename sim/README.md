# Zebros auto simulator

This is **not robot code**. Android Studio doesn't build this folder, and nothing here goes on the robot.

It runs our real auto code against a fake robot and field, so we can catch logic bugs before
we touch the robot. Pick the auto with `sim.auto=`:

| `sim.auto=` | Runs |
|---|---|
| `v4` | Zebros Auto V4 (`ZebrosAutoV4Base`), add `auto.PROFILE=chatgpt` for ChatGPT's timing |
| `v3` | Zebros Auto V3 (`ZebrosAutoBase`), the default |
| `autored` | the team's `AutoRed` (fixed ticks, open-loop shooter) |
| `odo` | the odometry skeleton auto (`ZebrosOdoAutoBase`) |
| `teleop_odo` | the "Zebros Odometry Drive Test" TeleOp, driven by a script: add `sim.teleScript=strafe` (or `strafe_nohold`, `turn_release`, `bump`, `poshold_bump`, `field_centric`, `turret_hold`) and `sim.pinpointPresent=true sim.autoSec=4`. `sim.pushAtSec/pushIps/pushDps` bump the robot. |

`auto.NAME=value` changes a setting in whichever auto you picked. For the fixed-spot autos (v4, autored, odo) also
add `sim.aimStartAtCell=true sim.startX=-52 sim.startY=10`, which lines the robot up like the team does by hand.

See `STRATEGY.md` for what it found about our auto options. The files named like FTC classes (`LinearOpMode.java`, `DcMotor.java`, `Limelight3A.java`, ...)
are fake versions, used only by the simulator.

## How to run it

You need Java (any version 8 or newer). From this folder:

```
bash run_sim.sh one red.json                         # one RED run
bash run_sim.sh one blue.json sim.red=false          # one BLUE run
bash run_sim.sh one test.json auto.TURRET_SIGN=-1    # change an auto setting
bash run_sim.sh mc many.json 300                     # 300 runs with random variation
bash run_sim.sh mc many.json 300 auto.USE_3D_AIM=false   # try an option over 300 runs
python3 plot.py red.json red.png                  # picture of a run (needs matplotlib)
```

Every simulator setting is in `SimConfig.java`, and you can change any of them with `sim.NAME=value`.

## New in Dec 15

- `sim.flapOpenLow=true` (default now): balls pass the flap at 0, like TeleOp ("Flap Open" = 0). `false` = the old
  assumption (pass at 0.3), which is what V3 was written for.
- Drive motors in RUN_TO_POSITION work (for AutoRed), and `getRuntime()` exists.
- Harder test knobs: `sim.shotTolIn`, `sim.speedTolPct`, `sim.feedJamProb`, `sim.latencyMaxMs`, `sim.flyTauMin/Max`,
  `sim.ballDropMin/Max`, `sim.startPosErrIn`, `sim.startHeadingErrDeg`, `sim.idealRpm`.
- The Monte Carlo summary has `points_p5` (5th percentile points) and `avgGoodPreloads`.
- The exact commands for every table in STRATEGY.md are at the bottom of that file.

## What it checks

- The auto's steps run in the right order and finish before 30 seconds.
- The flywheel gets to speed, and balls only go in while the flap is open during shooting.
- The turret points at the middle of the CELL's 4-tag sticker.
- AUTO points for each run: TIP (3+ good preload shots), LEAVE and PARK (ends near where a perfect run ends).
- Real-robot errors in the random runs: uneven strafing, battery sag, a turret that wasn't straight at INIT,
  a crooked camera, and bad camera frames.
- What happens with no Limelight, no turret, a backwards turret, a weak flywheel, dropped camera frames, and BLUE.

## What it can't tell you

- **Drive times.** The fake robot's speed and start spot are guesses, so it can't tell you the right path numbers.
- **Field positions.** The HIVE and tag spots are rough, from the game manual. The tag height (38 in) is a guess.
  The start spot (left of the HIVE, facing it, so we have to strafe right to see the tag) is a guess too.
- **Camera view.** Whether our Limelight can really read a tag that faces down, from our shooting spot.
- **Shot distance.** Whether 2300 RPM actually lands the ball in the CELL from our spot.

Those have to be checked on the real field.
