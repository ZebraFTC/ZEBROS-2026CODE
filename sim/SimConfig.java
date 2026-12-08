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

    // Start pose (RED values; BLUE is mirrored across x = 0 automatically)
    public double startX = -63, startY = 0, startHeadingDeg = 0;

    // Drivetrain (guess: goBILDA 312 rpm, 104 mm mecanum)
    public double driveMaxIps = 60;          // forward speed at power 1
    public double strafeEff = 0.80;          // strafing is slower than driving
    public double turnMaxDps = 220;          // spin speed at turn power 1
    public double wheelDeadband = 0.06;      // wheel power below this doesn't move the robot
    public double driveTau = 0.12;           // how fast speed changes (s)
    public double driveScale = 1.0;          // battery / carpet variation
    public double strafeDriftDps = 0.0;      // mecanum robots twist a little when strafing
    public double robotHalf = 9;             // 18 in robot

    // Flywheel (guess: 6000 rpm bare motor, 28 ticks/rev, b0 = 4000 means tau ~0.7 s)
    public double flyFreeTps = 2800;
    public double flyTau = 0.70;
    public double ballDropFrac = 0.15;       // flywheel speed lost per ball

    // Feeding
    public double feedFirstSec = 0.25;       // first ball reaches the flywheel
    public double feedIntervalSec = 0.30;    // then one ball every this many seconds
    public double flapSpeed = 2.0;           // servo units per second
    public double flapPassMin = 0.26;        // flap lets balls through at >= this (0.3 = open, 0 = closed)

    // Turret (435 rpm motor, 75:25)
    public boolean turretPresent = true;
    public double turretTicksPerDeg = (384.5 * 3.0) / 360.0;
    public double turretFreeTps = 384.5 * 435.0 / 60.0;
    public double turretFullPowerErrTicks = 40;
    public boolean turretPositiveIsRight = true;
    public double turretHardStopDeg = 90;

    // Limelight 3A on the chassis
    public boolean limelightPresent = true;
    public double camFwdIn = 5, camRightIn = 0, camHeightIn = 9, camPitchDeg = 30;
    public double hFovDeg = 54.5, vFovDeg = 42.0;
    public double fps = 50, latencyMs = 20;
    public double maxOffNormalDeg = 70;      // tag seen too edge-on won't decode
    public double minTagPx = 14;             // tag must be at least this many pixels wide
    public double imageWidthPx = 640;
    public double maxRangeIn = 150;
    public double txNoiseDeg = 0.3;
    public double blurDps = 150;             // spinning faster than this blurs the image
    public double frameDropProb = 0.0;       // chance a camera frame misses the tags (glare, bad decode)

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
        strafeDriftDps = (r.nextDouble() - 0.5) * 8;
        startY += (r.nextDouble() - 0.5) * 3;
        startHeadingDeg += (r.nextDouble() - 0.5) * 6;
        flyTau = 0.55 + 0.40 * r.nextDouble();
        ballDropFrac = 0.10 + 0.10 * r.nextDouble();
        camPitchDeg += (r.nextDouble() - 0.5) * 6;
        wheelDeadband = 0.04 + 0.04 * r.nextDouble();
        loopSec = 0.010 + 0.008 * r.nextDouble();
    }
}
