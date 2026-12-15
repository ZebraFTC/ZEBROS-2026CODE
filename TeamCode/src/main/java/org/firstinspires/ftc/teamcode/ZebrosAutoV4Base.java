package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Mechanisms.ShooterFeeder;
import org.firstinspires.ftc.teamcode.odometry.FieldConstants;
import org.firstinspires.ftc.teamcode.odometry.MecanumEncoderLocalizer;
import org.firstinspires.ftc.teamcode.odometry.Pose2d;
import org.firstinspires.ftc.teamcode.odometry.PoseAimer;

/**
 * Zebros 30415 BIOBUZZ auto, V4 ("Zebros Auto V4 RED/BLUE"). Simple on purpose.
 *
 * Why V4: V3 depended on finding the tag while strafing, and it had the flap backwards (TeleOp says
 * 0 = "Flap Open" and 0.3 = "Flap Closed", and so does the team's AutoRed). So V3 could never feed a ball.
 * V4 gets to the shooting spot the same way the team's AutoRed does (wheel encoders, no camera needed),
 * then uses the camera only to fine-tune the aim. If it can't see the tag, it shoots anyway from the known spot.
 *
 * The plan (RED; BLUE strafes the other way):
 *   1. Flywheel spins up (ADRC, like TeleOp) while we drive FORWARD_IN, then strafe STRAFE_IN to the right.
 *      The wheel encoders measure both moves and keep the robot from twisting. Turret held straight (like TeleOp).
 *   2. Stop and look for our HIVE tag for up to LOOK_SEC.
 *   3. Saw it: turn the robot until the tag is centered and stays centered for AIM_CONFIRM_FRAMES camera frames.
 *      Didn't see it: shoot anyway at the heading we drove in with (SHOOT_WITHOUT_TAG).
 *   4. Shoot one ball at a time: feed until the flywheel speed dips (a ball went out), stop feeding, let the
 *      flywheel get back to speed, re-aim if the tag drifted, then the next ball.
 *   5. If PARK_ENABLED: drive the park moves. Then turret straight, everything off.
 *
 * The two numbers that matter most: FORWARD_IN and STRAFE_IN. They copy AutoRed (100 and 500 ticks).
 * Start the robot in the same spot AutoRed uses.
 *
 * Every number you'll want to tune is in the TUNING section. The SETTINGS PROFILE picks Claude's or ChatGPT's
 * version of the shooting/aim timing (both were tested in the sim, see sim/STRATEGY.md).
 */
public abstract class ZebrosAutoV4Base extends LinearOpMode {

    /** true for RED, false for BLUE. Set by ZebrosAutoV4Red / ZebrosAutoV4Blue. */
    protected abstract boolean isRed();

    // =====================================================================
    // TUNING
    // =====================================================================

    // ---------- Path to the shooting spot (RED values, BLUE mirrors) ----------
    // AutoRed: drive(100 ticks forward), drive(500 ticks strafe right). 41.6 ticks = 1 in of wheel travel.
    public static double FORWARD_IN = 2.4;
    public static double STRAFE_IN = 12.0;          // wheel inches (the robot really moves ~80-90% of this sideways)
    public static double SHOOT_TURN_DEG = 0.0;      // optional turn at the spot before looking (+ = clockwise)
    public static double DRIVE_TICKS_PER_IN = 537.7 / (Math.PI * 104.0 / 25.4); // goBILDA 312 rpm, 104 mm wheels
    public static double STRAFE_SIGN = 1.0;         // flip to -1 if RED strafes LEFT

    // ---------- Driving ----------
    public static double DRIVE_POWER = 0.5;         // AutoRed uses 0.5
    public static double STRAFE_POWER = 0.6;        // V3 test: strafing below ~0.4 doesn't move the robot
    public static double MIN_DRIVE_POWER = 0.18;
    public static double MIN_STRAFE_POWER = 0.42;
    public static double STRAFE_MAX_POWER = 0.85;   // if the wheels stall, push harder up to this
    public static double DRIVE_KP = 0.12;           // power per inch left to go
    public static double HOLD_STRAIGHT_KP = 0.10;   // turn power per inch of wheel twist
    public static double RAMP_SEC = 0.0;            // ease into full power over this long (0 = off)
    public static double POS_TOL_IN = 0.4;
    public static double MOVE_TIMEOUT_SEC = 2.5;
    public static double SETTLE_SEC = 0.2;          // wait after a move
    public static double SETTLE_STILL_SEC = 0.0;    // also wait until the wheels have been still this long (max 0.6 s)
    public static double TURN_IN_PER_DEG = 0.26;    // wheel inches per robot degree (rough, for SHOOT_TURN_DEG and AIM_MAX_DEG)
    // If the drive encoders don't count (unplugged), moves fall back to time at these speeds.
    public static double FALLBACK_FWD_IPS = 25.0;   // at DRIVE_POWER
    public static double FALLBACK_STRAFE_IPS = 18.0;// at STRAFE_POWER

    // ---------- Camera / tags ----------
    public static boolean USE_CAMERA = true;
    public static int PIPELINE = 0;
    public static int[] RED_TAG_IDS = {30, 31, 32, 33, 34, 35, 36, 37};
    public static int[] BLUE_TAG_IDS = {38, 39, 40, 41, 42, 43, 44, 45};
    public static boolean ACCEPT_PRACTICE_TAGS = true;   // tags 1-3 count too. Turn OFF at competition.
    public static int[] PRACTICE_TAG_IDS = {1, 2, 3};
    public static long MAX_RESULT_AGE_MS = 250;
    public static double LOOK_SEC = 1.0;            // how long to look for the tag once we stop
    public static int FRAMES_TO_SEE = 2;            // fresh frames with our tag before we trust it
    public static boolean SHOOT_WITHOUT_TAG = true; // no tag? shoot anyway from the known spot

    // ---------- Aiming (turn the robot, turret stays straight like TeleOp) ----------
    public static boolean AIM_WITH_TURRET = false;  // true = aim with the turret instead of turning the robot
    public static boolean CAMERA_ON_TURRET = false; // only matters if AIM_WITH_TURRET
    public static double TX_OFFSET_DEG = 0.0;       // if "aimed" shots all miss to one side, change this
    public static double AIM_TOL_DEG = 1.5;
    public static int AIM_CONFIRM_FRAMES = 3;
    public static double AIM_TIMEOUT_SEC = 2.0;
    public static double AIM_MAX_DEG = 30.0;        // never turn more than this from the heading we drove in with
    public static double AIM_TURN_KP = 0.02;        // same as the TeleOp auto-align
    public static double AIM_MIN_TURN = 0.10;
    public static double AIM_MAX_TURN = 0.35;
    public static double REAIM_TOL_DEG = 2.5;       // between balls, re-aim if the tag drifted more than this

    // ---------- Turret ----------
    public static boolean USE_TURRET = true;        // false = there's no turret, don't touch it
    public static double TURRET_TICKS_PER_DEG = (384.5 * (75.0 / 25.0)) / 360.0;
    public static double TURRET_MAX_DEG = 60.0;     // 5 deg inside the 65 deg hard stop
    public static double TURRET_SIGN = 1.0;
    public static double TURRET_HOLD_POWER = 0.3;   // same as TeleOp's "locked at 0"
    public static double TURRET_AIM_POWER = 0.35;

    // ---------- Shooter ----------
    public static double SHOOT_RPM = 2300;          // gamepad2 dpad right preset in TeleOp
    public static boolean USE_ADRC = true;          // false = fixed power like AutoRed
    public static double FIXED_POWER = 0.5;
    public static double ADRC_B0 = 4000.0, ADRC_OMEGA_O = 40.0, ADRC_OMEGA_C = 10.0;   // from EncoderDriveTrain
    // Flap. TeleOp: gamepad2 A sets 0 and says "Flap Open", B sets 0.3 and says "Flap Closed". AutoRed shoots at 0.
    // (V3 had these swapped.) If no ball comes out at all, the auto tries the flap the other way once and says
    // "FLAP WAS BACKWARDS" on the Driver Station. If you see that, swap these two numbers.
    public static double FLAP_SHOOT = 0.0;
    public static double FLAP_HOLD = 0.3;
    // Safety net for practice. ChatGPT's advice: check the flap by hand before competition, then turn this off.
    public static boolean FLAP_AUTO_SWAP = true;
    public static double RAMP_POSITION = 0.8;       // same as TeleOp init
    public static int SHOTS = 4;
    public static double SHOOT_MAX_SEC = 7.0;
    public static double STOP_SHOOTING_BY_SEC = 24.0;

    // ---------- Settings profile ----------
    // "claude" or "chatgpt". Sets the shooting/aim timing numbers below in applyProfile().
    public static String PROFILE = "claude";
    public static double SPINUP_TOL = 0.05, SPEED_HOLD_SEC = 0.0, DIP_FRAC = 0.06, PULSE_MAX_SEC = 0.5;
    public static int PULSE_RETRIES = 2;
    public static double RECOVER_MAX_SEC = 0.8;
    public static boolean ABORT_IF_NO_RECOVER = false, CLOSE_FLAP_BETWEEN_SHOTS = false;

    // ---------- Park ----------
    // BIOBUZZ (TU13, per ChatGPT): LEAVE = not touching the field wall at the end of AUTO (we get that already if we
    // start against the wall). PARK = at least partly inside our LOADING ZONE (about 23 x 11 in, tape counts).
    // Measure where our LOADING ZONE is from the shooting spot, put the moves here, then turn this on.
    public static boolean PARK_ENABLED = false;     // OFF until someone measures the park spot
    public static double PARK_STRAFE_IN = -12.0;    // negative = back the way we came
    public static double PARK_FORWARD_IN = 18.0;    // PLACEHOLDER
    public static double PARK_BY_SEC = 25.0;

    // ---------- IMU (optional) ----------
    public static boolean USE_IMU = false;          // wheel encoders keep us straight. IMU only feeds the odometry readout.
    public static RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO = RevHubOrientationOnRobot.LogoFacingDirection.UP;
    public static RevHubOrientationOnRobot.UsbFacingDirection HUB_USB = RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

    // ---------- Odometry readout (watch only, doesn't drive anything) ----------
    public static boolean SHOW_ODOMETRY = true;

    // =====================================================================
    // Hardware and state
    // =====================================================================
    private DcMotorEx frontLeft, frontRight, backLeft, backRight, turret;
    private Servo ramp;
    private Limelight3A limelight;
    private IMU imu;
    private ShooterFeeder shooter;
    private MecanumEncoderLocalizer odo;

    private long matchStartNanos;
    private long lastLoopNanos;
    private String phase = "init", result = "-", driveMode = "encoders";
    private boolean encodersOk = true;

    // vision
    private boolean tagVisible = false, newFrame = false;
    private int tagId = -1, tagFrames = 0, tagsInCell = 0;
    private double tagTx = 0;
    private long lastFrameStamp = 0, lastSeenNanos = 0;
    private String allTagsSeen = "none";
    private boolean sawTagThisRun = false;

    // aiming
    private double turnAtSpot = 0;         // wheel-turn reading when we reached the spot
    private boolean aimConfirmed = false;
    private double turretTargetDeg = 0;
    private double strafePowerUsed = 0;

    // =====================================================================
    // Main
    // =====================================================================
    @Override
    public void runOpMode() {
        applyProfile();
        initHardware();

        while (opModeInInit()) {
            updateVision();
            telemetry.addData("Auto", "V4 %s | profile %s", isRed() ? "RED" : "BLUE", PROFILE);
            telemetry.addData("Path", "forward %.1f in, strafe %.1f in %s", FORWARD_IN, STRAFE_IN, isRed() ? "right" : "left");
            telemetry.addData("Limelight", limelight != null ? "ok" : "MISSING (will shoot blind)");
            telemetry.addData("Turret", turret != null ? "held straight" : "none");
            telemetry.addData("Flap", "shoot %.2f | hold %.2f (TeleOp: 0 = open)", FLAP_SHOOT, FLAP_HOLD);
            telemetry.addData("Wheel ticks", wheelTicksText());
            telemetry.addData("Calibrate", "push forward 24 in: DRIVE_TICKS_PER_IN = %.1f (now %.1f)",
                    avgTicks() / 24.0, DRIVE_TICKS_PER_IN);
            addTagTelemetry();
            telemetry.update();
        }
        if (isStopRequested()) {
            shutdown();
            return;
        }

        matchStartNanos = System.nanoTime();
        lastLoopNanos = matchStartNanos;
        resetDriveEncoders();
        if (odo != null) odo.setPose(FieldConstants.start(isRed()));
        if (turret != null) turret.setPower(TURRET_HOLD_POWER);
        shooter.setOn(true);
        double side = isRed() ? 1 : -1;

        // 1. Drive to the shooting spot. Flywheel spins up on the way.
        phase = "drive forward";
        move(FORWARD_IN, 0);
        phase = "strafe";
        move(0, side * STRAFE_IN);
        if (SHOOT_TURN_DEG != 0) {
            phase = "turn";
            turnByWheelInches(side * SHOOT_TURN_DEG * TURN_IN_PER_DEG);
        }
        settle();
        turnAtSpot = turnInches();   // the heading we drove in with (aiming stays within AIM_MAX_DEG of it)

        // 2. Look for the tag.
        boolean seen = false;
        if (USE_CAMERA && limelight != null) {
            phase = "look for tag";
            seen = waitFor(LOOK_SEC, () -> tagFrames >= FRAMES_TO_SEE);
        }

        // 3. Aim (or don't).
        boolean shootNow;
        if (seen) {
            phase = "aim";
            aimConfirmed = aimAndConfirm();
            shootNow = aimConfirmed || SHOOT_WITHOUT_TAG;
            result = aimConfirmed ? "aimed with the camera" : "saw the tag but couldn't confirm the aim";
        } else {
            shootNow = SHOOT_WITHOUT_TAG;
            result = (limelight == null ? "no Limelight" : "never saw our tag") + (shootNow ? ", shot blind" : ", didn't shoot");
        }

        // 4. Shoot.
        if (shootNow && !pastTime(STOP_SHOOTING_BY_SEC)) {
            phase = "shoot (preloads)";
            shootAll();
            result += " | " + shooter.shotsSeen() + " shots seen (" + shooter.why() + ")"
                    + (shooter.flapSwapped() ? " | FLAP WAS BACKWARDS, swap FLAP_SHOOT/FLAP_HOLD" : "");
        }

        // 5. Park.
        shooter.allOff();
        setTurretDeg(0);
        if (PARK_ENABLED && !pastTime(29.0)) {
            phase = "park";
            move(0, side * PARK_STRAFE_IN);
            move(PARK_FORWARD_IN, 0);
        }
        finish();
    }

    // =====================================================================
    // Steps
    // =====================================================================

    /** Shoot SHOTS balls with the ShooterFeeder. Between balls (feed off), re-aim if the tag drifted. */
    private void shootAll() {
        stopDrive();
        double maxSec = Math.min(SHOOT_MAX_SEC, STOP_SHOOTING_BY_SEC - matchSec());
        shooter.startShots(SHOTS, Math.max(0.5, maxSec));
        while (opModeIsActive()) {
            boolean aimOk = true;
            if (aimConfirmed && !shooter.busyFeeding() && tagVisible) {
                double err = aimErrorDeg();
                if (Math.abs(err) > REAIM_TOL_DEG) {
                    aimOk = false;
                    steer(err);   // nudge back on target before the next ball
                } else {
                    holdStill();
                }
            } else {
                holdStill();
            }
            updateAll(aimOk);
            ShooterFeeder.State s = shooter.state();
            if (s == ShooterFeeder.State.DONE || s == ShooterFeeder.State.OFF) break;
        }
        stopDrive();
    }

    /** Turn (or move the turret) until the tag stays centered for AIM_CONFIRM_FRAMES fresh frames. */
    private boolean aimAndConfirm() {
        long start = System.nanoTime();
        int good = 0;
        while (opModeIsActive() && secSince(start) < AIM_TIMEOUT_SEC) {
            updateAll(true);
            if (!tagVisible) {
                holdStill();
                good = 0;
                continue;
            }
            double err = aimErrorDeg();
            boolean on = steer(err);
            if (!on) good = 0;
            else if (newFrame) good++;
            if (good >= AIM_CONFIRM_FRAMES) {
                holdStill();
                return true;
            }
        }
        holdStill();
        return false;
    }

    /** How far off we are (deg, + = tag is to the right). */
    private double aimErrorDeg() {
        double err = tagTx - TX_OFFSET_DEG;
        if (AIM_WITH_TURRET && turret != null && !CAMERA_ON_TURRET) err -= TURRET_SIGN * turretDeg();
        return err;
    }

    /** One step toward the target. Returns true if we're on target right now. */
    private boolean steer(double errDeg) {
        if (AIM_WITH_TURRET && turret != null) {
            stopDrive();
            if (newFrame) setTurretDeg(turretTargetDeg + TURRET_SIGN * errDeg * (CAMERA_ON_TURRET ? 0.6 : 1.0));
            return Math.abs(errDeg) <= AIM_TOL_DEG;
        }
        if (Math.abs(errDeg) <= AIM_TOL_DEG) {
            holdStill();
            return true;
        }
        double turn = clamp(AIM_TURN_KP * errDeg, -AIM_MAX_TURN, AIM_MAX_TURN);   // tag right = turn clockwise
        if (Math.abs(turn) < AIM_MIN_TURN) turn = Math.signum(turn) * AIM_MIN_TURN;
        // don't wander off: stay within AIM_MAX_DEG of the heading we drove in with
        double turned = (turnInches() - turnAtSpot) / TURN_IN_PER_DEG;
        if ((turned > AIM_MAX_DEG && turn > 0) || (turned < -AIM_MAX_DEG && turn < 0)) turn = 0;
        setDrive(0, 0, turn);
        return false;
    }

    // =====================================================================
    // Driving (wheel encoders, robot frame)
    // =====================================================================

    /**
     * Move fwdIn forward and strafeIn right (wheel inches) at the same time, holding the heading with the
     * wheel encoders. Slows down near the end. Falls back to time if the encoders don't count.
     */
    private void move(double fwdIn, double strafeIn) {
        if (Math.abs(fwdIn) < 0.05 && Math.abs(strafeIn) < 0.05) return;
        if (!encodersOk) {
            timedMove(fwdIn, strafeIn);
            return;
        }
        double f0 = forwardInches(), s0 = strafeInches(), t0 = turnInches();
        boolean sideways = Math.abs(strafeIn) > Math.abs(fwdIn);
        double maxP = sideways ? STRAFE_POWER : DRIVE_POWER;
        double minP = sideways ? MIN_STRAFE_POWER : MIN_DRIVE_POWER;
        long start = System.nanoTime();
        long checkStart = start;
        double lastDone = 0;
        while (opModeIsActive() && secSince(start) < MOVE_TIMEOUT_SEC) {
            updateAll(true);
            double df = forwardInches() - f0, ds = strafeInches() - s0, dt = turnInches() - t0;
            double ef = fwdIn - df, es = strafeIn - ds;
            double left = Math.hypot(ef, es);
            if (left <= POS_TOL_IN) break;

            // encoders not counting at all?
            double done = Math.hypot(df, ds);
            if (secSince(start) > 0.3 && done < 0.05 && Math.hypot(fwdIn, strafeIn) > 1.0) {
                encodersOk = false;
                driveMode = "time (encoders not counting)";
                double scale = Math.max(0, 1 - done / Math.hypot(fwdIn, strafeIn));
                timedMove(ef * scale, es * scale);
                return;
            }
            // stalled? push harder (sideways), or call it close enough
            if (secSince(checkStart) > 0.3) {
                if (done - lastDone < 0.3) {
                    if (sideways && maxP < STRAFE_MAX_POWER) {
                        maxP = Math.min(STRAFE_MAX_POWER, maxP + 0.1);
                        minP = Math.min(maxP, minP + 0.1);
                    } else if (left < 1.5) {
                        break;
                    }
                }
                lastDone = done;
                checkStart = System.nanoTime();
            }

            double ramp = RAMP_SEC > 0 ? Math.min(1, 0.3 + secSince(start) / RAMP_SEC) : 1;
            double pf = DRIVE_KP * ef, ps = DRIVE_KP * es;
            double mag = Math.hypot(pf, ps);
            double cap = maxP * ramp;
            if (mag > cap) { pf *= cap / mag; ps *= cap / mag; }
            else if (mag < minP && mag > 1e-6) { pf *= minP / mag; ps *= minP / mag; }
            double pt = -HOLD_STRAIGHT_KP * dt;   // twisted clockwise (+) -> turn back counterclockwise
            setDrive(pf, ps, clamp(pt, -0.3, 0.3));
            strafePowerUsed = Math.max(strafePowerUsed, Math.abs(ps));
        }
        stopDrive();
    }

    private void turnByWheelInches(double inches) {
        double t0 = turnInches();
        long start = System.nanoTime();
        while (opModeIsActive() && secSince(start) < 2.0) {
            updateAll(true);
            double err = inches - (turnInches() - t0);
            if (Math.abs(err) < 0.15) break;
            double p = clamp(0.15 * err, -0.35, 0.35);
            if (Math.abs(p) < AIM_MIN_TURN) p = Math.signum(p) * AIM_MIN_TURN;
            setDrive(0, 0, p);
        }
        stopDrive();
    }

    private void timedMove(double fwdIn, double strafeIn) {
        if (Math.abs(fwdIn) > 0.05) timed(Math.signum(fwdIn) * DRIVE_POWER, 0, Math.abs(fwdIn) / FALLBACK_FWD_IPS);
        if (Math.abs(strafeIn) > 0.05) timed(0, Math.signum(strafeIn) * STRAFE_POWER, Math.abs(strafeIn) / FALLBACK_STRAFE_IPS);
    }

    private void timed(double f, double s, double sec) {
        long start = System.nanoTime();
        while (opModeIsActive() && secSince(start) < sec) {
            updateAll(true);
            setDrive(f, s, 0);
        }
        stopDrive();
    }

    /** Stop, then wait SETTLE_SEC (and until the wheels are still for SETTLE_STILL_SEC, max 0.6 s). */
    private void settle() {
        stopDrive();
        long start = System.nanoTime();
        long stillSince = System.nanoTime();
        int[] last = ticks();
        while (opModeIsActive()) {
            updateAll(true);
            int[] now = ticks();
            boolean moving = false;
            for (int i = 0; i < 4; i++) if (Math.abs(now[i] - last[i]) > 2) moving = true;
            last = now;
            if (moving) stillSince = System.nanoTime();
            double t = secSince(start);
            if (t >= SETTLE_SEC && (SETTLE_STILL_SEC <= 0 || secSince(stillSince) >= SETTLE_STILL_SEC)) break;
            if (t > SETTLE_SEC + 0.6) break;
        }
    }

    private void holdStill() { stopDrive(); }

    // =====================================================================
    // Vision (same idea as V3: closest of our tags, averaged over its CELL's 4-tag sticker)
    // =====================================================================
    private void updateVision() {
        boolean seen = false;
        newFrame = false;
        allTagsSeen = "none";
        if (limelight != null && USE_CAMERA) {
            LLResult res = limelight.getLatestResult();
            if (res != null && res.isValid() && res.getStaleness() <= MAX_RESULT_AGE_MS) {
                long stamp = res.getControlHubTimeStampNanos();
                newFrame = stamp != lastFrameStamp;
                lastFrameStamp = stamp;
                StringBuilder ids = new StringBuilder();
                double bestTa = -1;
                for (LLResultTypes.FiducialResult fr : res.getFiducialResults()) {
                    int id = fr.getFiducialId();
                    if (ids.length() > 0) ids.append(", ");
                    ids.append(id).append(isOurTag(id) ? "" : " (ignored)");
                    if (!isOurTag(id)) continue;
                    // pick the tag closest to the middle of the picture
                    double score = 100 - Math.abs(fr.getTargetXDegrees());
                    if (score > bestTa) {
                        bestTa = score;
                        tagId = id;
                        seen = true;
                    }
                }
                if (ids.length() > 0) allTagsSeen = ids.toString();
                if (seen) {
                    boolean cell = tagId >= 30 && tagId <= 45;
                    int cellNo = (tagId - 30) / 4;
                    double sum = 0;
                    int n = 0;
                    for (LLResultTypes.FiducialResult fr : res.getFiducialResults()) {
                        int id = fr.getFiducialId();
                        boolean use = cell ? (id >= 30 && id <= 45 && (id - 30) / 4 == cellNo) : id == tagId;
                        if (!use) continue;
                        sum += fr.getTargetXDegrees();
                        n++;
                    }
                    tagTx = sum / n;
                    tagsInCell = n;
                }
            }
        }
        tagVisible = seen;
        if (!seen) tagFrames = 0;
        else {
            lastSeenNanos = System.nanoTime();
            if (newFrame) tagFrames++;
            if (opModeIsActive()) sawTagThisRun = true;
        }
    }

    private boolean isOurTag(int id) {
        if (ACCEPT_PRACTICE_TAGS) for (int p : PRACTICE_TAG_IDS) if (p == id) return true;
        int[] ids = isRed() ? RED_TAG_IDS : BLUE_TAG_IDS;
        for (int a : ids) if (a == id) return true;
        return false;
    }

    // =====================================================================
    // Loop
    // =====================================================================
    private void updateAll(boolean aimOk) {
        long now = System.nanoTime();
        lastLoopNanos = now;
        shooter.update(aimOk);
        updateVision();
        if (odo != null) {
            try {
                odo.update();
            } catch (Exception e) {
                odo = null;   // never let the readout break the auto
            }
        }

        telemetry.addData("Phase", phase);
        telemetry.addData("Result", result);
        telemetry.addData("Time", "%.1f s", matchSec());
        telemetry.addData("Drive", "%s | fwd %.1f | strafe %.1f | twist %.2f in | strafe power %.2f",
                driveMode, forwardInches(), strafeInches(), turnInches(), strafePowerUsed);
        addTagTelemetry();
        telemetry.addData("Aim", aimConfirmed ? "confirmed" : "not confirmed");
        telemetry.addData("Shooter", "%s | %.0f / %.0f ticks/s | shots %d (%d pulses) %s",
                shooter.state(), shooter.velocity(), shooter.targetTicksPerSec(), shooter.shotsSeen(),
                shooter.pulses(), shooter.why());
        if (shooter.softShots() > 0) telemetry.addData("Small dips", "%d shots had a small speed dip: lower DIP_FRAC", shooter.softShots());
        if (shooter.flapSwapped()) telemetry.addLine("FLAP WAS BACKWARDS: swap FLAP_SHOOT and FLAP_HOLD in the code");
        if (turret != null) telemetry.addData("Turret", "%.1f deg (target %.1f)", turretDeg(), turretTargetDeg);
        if (odo != null && SHOW_ODOMETRY) {
            Pose2d p = odo.getPose();
            telemetry.addData("Odometry", "%s | %s", p, odo.status());
            telemetry.addData("Pose aim", PoseAimer.solve(p, null, FieldConstants.goalX(isRed()), FieldConstants.goalY(isRed())));
        }
        telemetry.update();
    }

    private void addTagTelemetry() {
        telemetry.addData("Tag", tagVisible ? String.format("ID %d (%d on sticker) | tx %.1f | frames %d", tagId, tagsInCell, tagTx, tagFrames) : "none of ours");
        telemetry.addData("Camera sees", allTagsSeen);
    }

    private interface Cond { boolean ok(); }

    private boolean waitFor(double sec, Cond c) {
        long start = System.nanoTime();
        while (opModeIsActive() && secSince(start) < sec) {
            holdStill();
            updateAll(true);
            if (c.ok()) return true;
        }
        return false;
    }

    private double matchSec() { return (System.nanoTime() - matchStartNanos) / 1e9; }
    private boolean pastTime(double s) { return matchSec() >= s; }
    private static double secSince(long nanos) { return (System.nanoTime() - nanos) / 1e9; }
    private static double clamp(double v, double lo, double hi) { return Math.max(lo, Math.min(hi, v)); }

    // =====================================================================
    // Low level
    // =====================================================================

    /** Same mecanum math as TeleOp. fwd +, strafe + = right, turn + = clockwise. */
    private void setDrive(double fwd, double strafe, double turn) {
        strafe *= STRAFE_SIGN;
        double fl = fwd + turn + strafe, fr = fwd - turn - strafe, bl = fwd + turn - strafe, br = fwd - turn + strafe;
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(fr)), Math.max(Math.abs(bl), Math.abs(br))));
        frontLeft.setPower(fl / max);
        frontRight.setPower(fr / max);
        backLeft.setPower(bl / max);
        backRight.setPower(br / max);
    }

    private void stopDrive() { setDrive(0, 0, 0); }

    private int[] ticks() {
        return new int[]{frontLeft.getCurrentPosition(), frontRight.getCurrentPosition(),
                backLeft.getCurrentPosition(), backRight.getCurrentPosition()};
    }

    private double forwardInches() {
        int[] t = ticks();
        return (t[0] + t[1] + t[2] + t[3]) / 4.0 / DRIVE_TICKS_PER_IN;
    }

    private double strafeInches() {
        int[] t = ticks();
        return (t[0] - t[1] - t[2] + t[3]) / 4.0 / DRIVE_TICKS_PER_IN * STRAFE_SIGN;
    }

    /** Wheel inches turned clockwise. */
    private double turnInches() {
        int[] t = ticks();
        return (t[0] - t[1] + t[2] - t[3]) / 4.0 / DRIVE_TICKS_PER_IN;
    }

    private double avgTicks() {
        int[] t = ticks();
        return (t[0] + t[1] + t[2] + t[3]) / 4.0;
    }

    private String wheelTicksText() {
        int[] t = ticks();
        return "FL " + t[0] + " | FR " + t[1] + " | BL " + t[2] + " | BR " + t[3];
    }

    private void resetDriveEncoders() {
        for (DcMotorEx m : new DcMotorEx[]{frontLeft, frontRight, backLeft, backRight}) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    private void setTurretDeg(double deg) {
        if (turret == null) return;
        turretTargetDeg = clamp(deg, -TURRET_MAX_DEG, TURRET_MAX_DEG);
        turret.setTargetPosition((int) Math.round(turretTargetDeg * TURRET_TICKS_PER_DEG));
        turret.setPower(AIM_WITH_TURRET ? TURRET_AIM_POWER : TURRET_HOLD_POWER);
    }

    private double turretDeg() {
        return turret == null ? 0 : turret.getCurrentPosition() / TURRET_TICKS_PER_DEG;
    }

    private void finish() {
        phase = "turret home";
        shooter.allOff();
        stopDrive();
        if (turret != null) {
            setTurretDeg(0);
            long start = System.nanoTime();
            while (opModeIsActive() && secSince(start) < 1.0 && Math.abs(turretDeg()) > 1.0) updateAll(true);
        }
        phase = "done";
        updateAll(true);
        shutdown();
    }

    private void shutdown() {
        stopDrive();
        shooter.allOff();
        if (limelight != null) limelight.stop();
    }

    /**
     * Claude's and ChatGPT's versions of the timing numbers. Both were run in the sim with the same random seeds.
     * Only the numbers listed here change with PROFILE. Anything else in TUNING is the same for both.
     */
    private static void applyProfile() {
        boolean gpt = "chatgpt".equalsIgnoreCase(PROFILE);
        DRIVE_POWER = gpt ? 0.55 : 0.5;
        RAMP_SEC = gpt ? 0.4 : 0.25;   // both: ease into power so the wheels don't slip (tune on the robot)
        SETTLE_STILL_SEC = gpt ? 0.2 : 0.0;
        FRAMES_TO_SEE = gpt ? 3 : 2;
        AIM_MAX_TURN = gpt ? 0.25 : 0.35;
        AIM_TIMEOUT_SEC = gpt ? 1.5 : 2.0;
        SPINUP_TOL = gpt ? 0.03 : 0.05;
        SPEED_HOLD_SEC = gpt ? 0.15 : 0.0;
        DIP_FRAC = gpt ? 0.07 : 0.06;
        PULSE_MAX_SEC = gpt ? 0.4 : 0.5;
        PULSE_RETRIES = gpt ? 1 : 2;
        RECOVER_MAX_SEC = gpt ? 1.5 : 0.8;
        ABORT_IF_NO_RECOVER = gpt;
        CLOSE_FLAP_BETWEEN_SHOTS = gpt;
        STOP_SHOOTING_BY_SEC = gpt ? 22.0 : 24.0;
    }

    private void initHardware() {
        frontLeft = hardwareMap.get(DcMotorEx.class, "FL");
        frontRight = hardwareMap.get(DcMotorEx.class, "FR");
        backLeft = hardwareMap.get(DcMotorEx.class, "BL");
        backRight = hardwareMap.get(DcMotorEx.class, "BR");
        for (DcMotorEx m : new DcMotorEx[]{frontLeft, frontRight, backLeft, backRight}) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        ramp = hardwareMap.get(Servo.class, "Ramp");
        ramp.setPosition(RAMP_POSITION);

        shooter = new ShooterFeeder(hardwareMap, ADRC_B0, ADRC_OMEGA_O, ADRC_OMEGA_C);
        shooter.rpm = SHOOT_RPM;
        shooter.useAdrc = USE_ADRC;
        shooter.fixedPower = FIXED_POWER;
        shooter.flapShoot = FLAP_SHOOT;
        shooter.flapHold = FLAP_HOLD;
        shooter.spinupTol = SPINUP_TOL;
        shooter.speedHoldSec = SPEED_HOLD_SEC;
        shooter.dipFrac = DIP_FRAC;
        shooter.pulseMaxSec = PULSE_MAX_SEC;
        shooter.pulseRetries = PULSE_RETRIES;
        shooter.recoverMaxSec = RECOVER_MAX_SEC;
        shooter.abortIfNoRecover = ABORT_IF_NO_RECOVER;
        shooter.closeFlapBetweenShots = CLOSE_FLAP_BETWEEN_SHOTS;
        shooter.autoSwapFlap = FLAP_AUTO_SWAP;
        shooter.holdBalls();

        // Turret: zeroed here, so it must point straight ahead at INIT (same as TeleOp).
        turret = USE_TURRET ? hardwareMap.tryGet(DcMotorEx.class, "Turret") : null;
        if (turret != null) {
            turret.setDirection(DcMotorSimple.Direction.FORWARD);
            turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            turret.setTargetPosition(0);
            turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            turret.setPower(0);
        }

        try {
            limelight = USE_CAMERA ? hardwareMap.tryGet(Limelight3A.class, "limelight") : null;
            if (limelight != null) {
                limelight.setPollRateHz(100);
                limelight.pipelineSwitch(PIPELINE);
                limelight.start();
            }
        } catch (Exception e) {
            limelight = null;
        }

        if (USE_IMU) {
            imu = hardwareMap.tryGet(IMU.class, "imu");
            if (imu != null) {
                imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(HUB_LOGO, HUB_USB)));
                imu.resetYaw();
            }
        }
        if (SHOW_ODOMETRY) {
            try {
                odo = new MecanumEncoderLocalizer(frontLeft, frontRight, backLeft, backRight, imu);
            } catch (Exception e) {
                odo = null;
            }
        }
    }
}
