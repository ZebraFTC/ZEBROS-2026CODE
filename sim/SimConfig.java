package zsim;

import java.lang.reflect.Field;
import java.util.Random;

/**
 * Every assumption the simulator makes about the robot and the field.
 * Units: inches, degrees, seconds. Field origin is the center. Red half is x < 0.
 * Audience wall is y = -72. Heading 0 = facing +x (toward the field center for red), CCW positive.
 */
public class SimConfig {
    public boolean red = true;
    public long seed = 1;

    // Which auto to run: v3 (ZebrosAutoBase), v4 (ZebrosAutoV4Base), odo (ZebrosOdoAutoBase), autored (team's AutoRed)
    public String auto = "v3";
    // Start pose for the fixed-spot autos (v4, autored, odo): put the robot at (startX, startY) and turn it so
    // that after planFwdIn forward + planStrafeIn right (wheel inches, strafe really moves strafeEff of that)
    // it faces the middle of our up CELL. That's how the team lines up AutoRed by hand.
    public boolean aimStartAtCell = false;
    public double planFwdIn = 2.4, planStrafeIn = 12.0;
    public double startPosErrIn = 1.5, startHeadingErrDeg = 3.0;   // Monte Carlo: placement error (+/-)

    // Start pose (RED values; BLUE is mirrored across x = 0 automatically).
    // GUESS for the simple auto: facing the HIVE, off to the left of it, so the camera can't see the
    // tags until we strafe right. startX = -63 is touching the alliance wall.
    public double startX = -52, startY = 40, startHeadingDeg = 0;

    // Drivetrain (guess: goBILDA 312 rpm, 104 mm mecanum)
    public double driveMaxIps = 60;          // forward speed at power 1
    public double strafeEff = 0.80;          // strafing is slower than driving
    public double turnMaxDps = 220;          // spin speed at turn power 1
    public double wheelDeadband = 0.06;      // wheel power below this doesn't move the robot
    public double strafeStall = 0.0;         // pure strafe at or below this power: wheels stall, robot doesn't move
    public double driveTau = 0.12;           // how fast speed changes (s)
    public double driveScale = 1.0;          // battery / carpet variation
    public double strafeDriftDps = 0.0;      // mecanum robots twist a little when strafing
    public double strafeAsym = 0.0;          // strafes this much faster right than left (0.05 = 5%)
    public double batterySag = 0.0;          // drive gets this much slower once the flywheel has shot
    public double strafeDriftRange = 4;      // Monte Carlo: twist while strafing, +/- deg/s
    public double strafeAsymRange = 0.08;    // Monte Carlo: right vs left strafe speed, +/- fraction
    public double batterySagMax = 0.08;      // Monte Carlo: up to this much slower after shooting
    public double robotHalf = 9;             // 18 in robot
    public double driveTicksPerIn = 537.7 / (Math.PI * 104.0 / 25.4); // drive encoders (goBILDA 312, 104 mm)
    public boolean driveEncodersWork = true;  // false = encoder wires unplugged (always reads 0)

    // Flywheel (guess: 6000 rpm bare motor, 28 ticks/rev, b0 = 4000 means tau ~0.7 s)
    public double flyFreeTps = 2800;
    public double flyTau = 0.70;
    public double ballDropFrac = 0.15;       // flywheel speed lost per ball

    // Feeding
    public double feedFirstSec = 0.25;       // first ball reaches the flywheel
    public double feedIntervalSec = 0.30;    // then one ball every this many seconds
    public double flapSpeed = 2.0;           // servo units per second
    public double flapPassMin = 0.26;        // flap lets balls through at >= this (0.3 = open, 0 = closed)
    // TeleOp says gamepad2 A = 0 = "Flap Open", B = 0.3 = "Flap Closed", and AutoRed shoots at 0.
    // true = that's the real robot (balls pass at flap <= 0.04). false = the old sim assumption (pass at >= 0.26).
    public boolean flapOpenLow = true;
    public double feedJamProb = 0.0;         // chance each ball sticks for feedJamSec before it goes
    public double feedJamSec = 0.6;
    public double idealRpm = 2300;           // flywheel speed that actually makes the shot (scoring checks this)
    public double shotTolIn = 5.0;           // a good shot lands within this far of the CELL middle (sideways)
    public double speedTolPct = 7.0;         // ...and the flywheel is within this % of idealRpm
    public double flyTauMin = 0.55, flyTauMax = 0.95;       // Monte Carlo: flywheel spin-up time constant range
    public double ballDropMin = 0.10, ballDropMax = 0.20;   // Monte Carlo: speed lost per ball range

    // Turret (435 rpm motor, 75:25)
    public boolean turretPresent = true;
    public double turretTicksPerDeg = (384.5 * 3.0) / 360.0;
    public double turretFreeTps = 384.5 * 435.0 / 60.0;
    public double turretFullPowerErrTicks = 40;
    public boolean turretPositiveIsRight = true;
    public double turretHardStopDeg = 90;
    public double turretZeroErrDeg = 0;      // turret wasn't exactly straight when INIT zeroed it
    public double turretZeroErrRange = 2.5;  // Monte Carlo: +/- this much (0 = homing sensor)

    // Limelight 3A on the chassis
    public boolean limelightPresent = true;
    public double camFwdIn = 5, camRightIn = 0, camHeightIn = 9, camPitchDeg = 30;
    public double hFovDeg = 54.5, vFovDeg = 42.0;
    public double fps = 50, latencyMs = 20;
    public double latencyMaxMs = 0;
    // Pinpoint odometry computer (reports the true pose, plus a little noise), and TeleOp test helpers
    public boolean pinpointPresent = false;
    public double pinpointNoiseIn = 0.05;
    public String teleScript = "";            // scripted driver for TeleOp tests (see Runner.script)
    public double pushAtSec = -1, pushIps = 0, pushDps = 0;   // a bump: sideways speed + spin added at this time          // Monte Carlo: if > 20, latency is random between 20 and this
    public double maxOffNormalDeg = 70;      // tag seen too edge-on won't decode
    public double minTagPx = 14;             // tag must be at least this many pixels wide
    public double imageWidthPx = 640;
    public double maxRangeIn = 150;
    public double txNoiseDeg = 0.3;
    public double blurDps = 150;             // spinning faster than this blurs the image
    public double frameDropProb = 0.0;       // chance a camera frame misses the tags (glare, bad decode)
    public double camYawErrDeg = 0;          // camera mounted a little crooked
    public double poseNoiseFrac = 0.01;      // 3D tag position noise, as a fraction of distance

    // Field (approximate BIOBUZZ layout from the game manual)
    public double tagSizeIn = 3.25;
    public double tagSpacingIn = 4.25;       // center-to-center inside one 4-tag cluster
    public double tagHeightIn = 38;          // bottom of a CELL (guess; manual gives pivot at 43.95)
    public double hiveX = 10;                // each alliance HIVE center is this far from the center line
    public double cellY = 9.4;               // the two CELLs are ~18.8 in apart
    public String upCells = "34,38";         // first tag ID of each upward-facing CELL ("" = none)
    public double hiveHalfX = 19.5, hiveHalfY = 24.7; // HIVE base footprint (38.95 x 49.46)

    // Game pieces
    public int preload = 4;
    public int pollenAtPickup = 4;
    public double pickupEverySec = 0.30;
    public double pickupMinFwdIps = 2;

    // Scoring (AUTO): TIP 20, LEAVE 3, PARK 5
    public int ballsToTip = 3;               // up CELL starts with 3 NECTAR; ~3 POLLEN more tips it
    public double parkTolIn = 9;             // "parked" = ended within this far of where a perfect run ends
    public double leaveMinIn = 12;           // "left" = ended at least this far from the start

    public double headingNoiseDeg = 0;       // start heading error, added after aimStartAtCell picks the heading
    public double startDx = 0, startDy = 0;  // start position error (the heading is NOT corrected for it)

    // Loop and match
    public double loopSec = 0.012, loopJitter = 0.003;
    public double initSec = 1.0;
    public double autoSec = 30.0;

    /** key=value overrides, e.g. camPitchDeg=20 */
    public void set(String key, String value) throws Exception {
        Field f = SimConfig.class.getField(key);
        Class<?> t = f.getType();
        if (t == double.class) f.setDouble(this, Double.parseDouble(value));
        else if (t == int.class) f.setInt(this, Integer.parseInt(value));
        else if (t == long.class) f.setLong(this, Long.parseLong(value));
        else if (t == boolean.class) f.setBoolean(this, Boolean.parseBoolean(value));
        else f.set(this, value);
    }

    /** Random real-world variation for Monte Carlo runs. */
    public void randomize(Random r) {
        driveScale *= 0.90 + 0.20 * r.nextDouble();
        strafeEff = 0.70 + 0.20 * r.nextDouble();
        strafeDriftDps = (r.nextDouble() - 0.5) * 2 * strafeDriftRange;
        startDx = (r.nextDouble() - 0.5) * 2 * (aimStartAtCell ? startPosErrIn : 0);
        startDy = (r.nextDouble() - 0.5) * 2 * (aimStartAtCell ? startPosErrIn : 1.5);
        headingNoiseDeg = (r.nextDouble() - 0.5) * 2 * (aimStartAtCell ? startHeadingErrDeg : 3.0);
        flyTau = flyTauMin + (flyTauMax - flyTauMin) * r.nextDouble();
        ballDropFrac = ballDropMin + (ballDropMax - ballDropMin) * r.nextDouble();
        camPitchDeg += (r.nextDouble() - 0.5) * 6;
        wheelDeadband = 0.04 + 0.04 * r.nextDouble();
        loopSec = 0.010 + 0.008 * r.nextDouble();
        // Real-robot errors the timed paths and the aim can't see
        strafeAsym = (r.nextDouble() - 0.5) * 2 * strafeAsymRange;
        batterySag = batterySagMax * r.nextDouble();
        turretZeroErrDeg = (r.nextDouble() - 0.5) * 2 * turretZeroErrRange;
        camYawErrDeg = (r.nextDouble() - 0.5) * 3;           // +/- 1.5 deg
        frameDropProb = Math.max(frameDropProb, 0.20 * r.nextDouble());
        if (latencyMaxMs > 20) latencyMs = 20 + (latencyMaxMs - 20) * r.nextDouble();
    }
}
