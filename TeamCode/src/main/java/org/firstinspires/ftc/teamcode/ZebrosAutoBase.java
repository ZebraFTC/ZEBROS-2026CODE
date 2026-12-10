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
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.Mechanisms.ADRC_driver;

/**
 * Zebros 30415 BIOBUZZ auto, V3 ("Zebros Auto V3 RED/BLUE"). Simple version: find the HIVE, aim, shoot the preloads.
 *
 * We don't have odometry, so we use the AprilTags on our HIVE to know when we're in a spot we can shoot from.
 *
 * V3 fixes (Dec 10 robot test: it drove forward, never strafed, then drove forward again and stopped):
 *   - Forward move is now 5 in (was 8).
 *   - Strafe was way too weak (0.35 power). TeleOp needs a 1.7x strafe boost, so 0.35 barely moved the robot.
 *     Now it starts at 0.5, and if the wheels still aren't turning it pushes harder, up to 0.8.
 *   - Practice tags 1, 2, 3 (what TeleOp tracks) now count too. Before, only the real field tags (30-45) counted,
 *     so on a practice field it never "saw" a tag, gave up, and drove 18 in forward to park.
 *   - The park drive is OFF for now (PARK_ENABLED), so the only forward move is the 5 in one.
 *   - The Driver Station now shows every tag ID the camera sees, wheel ticks, and strafe power.
 *
 * The plan:
 *   1. Drive forward FORWARD_IN (5 in). The flywheel spins up while we drive (the flap stays closed).
 *   2. Strafe to the side (right on RED, left on BLUE) until the Limelight sees one of OUR HIVE tags
 *      in a few camera frames in a row. Then stop.
 *   3. Aim the turret at the tag (or turn the robot if there's no turret).
 *      We only call it "aimed" once the aim stays on target for several fresh camera frames in a row.
 *   4. Shoot the preloaded balls. Balls only feed while the flywheel is at speed AND we're still aimed.
 *      If the aim slips, feeding pauses until it's back.
 *   5. Only if PARK_ENABLED: strafe back the same distance we strafed out, then drive forward into the parking spot.
 *      Either way the turret swings back to straight ahead at the end (TeleOp zeroes it at INIT).
 *
 * If we never see our tag, or we can't confirm the aim, we DON'T shoot.
 * At PARK_BY_SEC we stop whatever we're doing (and park, if PARK_ENABLED).
 *
 * If it does something weird, read "Result" and "Camera sees" on the Driver Station after the run.
 *
 * Encoders: the drive wheels measure every move in inches (forward, strafe back, park), and cap how far we strafe.
 * The turret encoder aims, and the flywheel encoder keeps the shooter at speed.
 * If the drive encoders don't count (a wire is unplugged), it falls back to timed moves on its own.
 *
 * Every number you'll want to tune is in the TUNING section right below.
 * Write things for RED. BLUE strafes the other way automatically.
 */
public abstract class ZebrosAutoBase extends LinearOpMode {

    /** true for RED, false for BLUE. Set by ZebrosAutoRed / ZebrosAutoBlue. */
    protected abstract boolean isRed();

    // =====================================================================
    // TUNING
    // =====================================================================

    // ---------- Drive encoders ----------
    // Moves are measured in inches, so battery level and carpet don't change them.
    // To check DRIVE_TICKS_PER_IN: push the robot forward exactly 24 in during INIT and read "Drive" on the screen.
    public static boolean USE_DRIVE_ENCODERS = true;
    public static double DRIVE_TICKS_PER_IN = 537.7 / (Math.PI * 104.0 / 25.4); // goBILDA 312 rpm, 104 mm mecanum wheels
    // How far to drive forward off the wall before looking for the tag. The tags are up high, so don't get too close.
    // If the robot goes a lot more or less than 5 in, fix DRIVE_TICKS_PER_IN (see "Calibrate" on the INIT screen).
    public static double FORWARD_IN = 5.0;
    public static double MAX_STRAFE_IN = 48.0;      // still no tag after strafing this far (wheel inches)? give up, don't shoot
    public static double SLOW_DOWN_IN = 3.0;        // ease off power over the last few inches so it doesn't overshoot
    public static double MIN_DRIVE_POWER = 0.20;    // lowest power while slowing down (has to still move the robot)
    public static double ENCODER_CHECK_SEC = 0.25;  // wheels haven't counted by then? the encoders aren't working, use time

    // ---------- Park (OFF for now) ----------
    // Turn this on once the forward + strafe + tag part works. It strafes back, then drives forward PARK_FORWARD_IN.
    public static boolean PARK_ENABLED = false;
    public static double PARK_FORWARD_IN = 18.0;    // PLACEHOLDER: forward into the parking spot after strafing back
    public static double PARK_RETURN_SCALE = 1.0;   // 1.0 = strafe back exactly as far as we went out. Less = stop short
    public static double PARK_POWER = 0.40;
    public static double PARK_FORWARD_SEC = 0.80;   // only used if the drive encoders aren't working
    public static double PARK_BY_SEC = 23.0;        // stop strafing/aiming/shooting at this time (and park if PARK_ENABLED)

    // ---------- Driving ----------
    public static double FORWARD_POWER = 0.35;
    public static double FORWARD_SEC = 0.30;        // only used if the drive encoders aren't working (about 5 in)
    // Strafe power. 0.35 was too weak to move the robot sideways (TeleOp boosts strafe 1.7x for a reason).
    // It starts at STRAFE_POWER. If the wheel encoders say the wheels are barely turning, it adds 0.1 every
    // quarter second, up to STRAFE_MAX_POWER.
    public static double STRAFE_POWER = 0.50;
    public static double STRAFE_MAX_POWER = 0.80;
    public static double STRAFE_MIN_SPEED_IPS = 6.0; // wheels slower than this (inches per second) = push harder
    public static double MIN_STRAFE_SEC = 0.0;      // strafe at least this long before a tag can stop us
    public static double MAX_STRAFE_SEC = 3.0;      // time limit on the strafe too, in case the encoders aren't working
    public static double LAST_LOOK_SEC = 0.75;      // after the strafe times out, look once more sitting still
    public static double SETTLE_SEC = 0.25;         // short stop after each move so the robot settles
    public static double STRAFE_SIGN = 1.0;         // flip to -1 if RED strafes left instead of right

    // ---------- Limelight / AprilTags ----------
    public static int PIPELINE = 0;
    // BIOBUZZ HIVE tags (on the bottom of each CELL, facing down). Only our alliance's tags count.
    // Your TeleOp turret code uses 1, 2, 3. If you test with those printed tags, add them here.
    // An empty list {} means "any tag counts".
    public static int[] RED_TAG_IDS = {30, 31, 32, 33, 34, 35, 36, 37};
    public static int[] BLUE_TAG_IDS = {38, 39, 40, 41, 42, 43, 44, 45};
    // Practice tags. TeleOp's turret tracks 1, 2, 3, so that's probably what's on your practice field.
    // With this on, they count for BOTH alliances. Turn it off at competition if tags 1-3 are on the real field.
    public static boolean ACCEPT_PRACTICE_TAGS = true;
    public static int[] PRACTICE_TAG_IDS = {1, 2, 3};
    public static boolean AIM_AT_CELL_CENTER = true; // average the 4 tags on a CELL's sticker instead of aiming at one corner
    public static int FRAMES_TO_DETECT = 3;         // need our tag in this many fresh camera frames in a row to stop strafing
    public static long MAX_RESULT_AGE_MS = 250;     // ignore old Limelight results

    // ---------- Camera mount (MEASURE THESE on the robot) ----------
    // The Limelight is tilted up and sits in front of the turret, so its plain tx angle is off when the tag is
    // to the side (about 6 degrees in the sim). With these numbers we use the tag's 3D position to get the
    // real angle from the turret's center. Set USE_3D_AIM = false to aim with plain tx like TeleOp does.
    public static boolean USE_3D_AIM = true;
    public static double CAM_PITCH_DEG = 30.0;      // how far the camera tilts up from level
    public static double CAM_FWD_IN = 5.0;          // how far the camera is in front of the turret's center (robot center if no turret)
    public static double CAM_RIGHT_IN = 0.0;        // how far the camera is to the right of that center

    // ---------- Aiming ----------
    public static double TX_OFFSET_DEG = 0.0;       // if shots go left/right when "aimed", change this
    public static double AIM_TOLERANCE_DEG = 1.5;   // how close counts as aimed when we first confirm
    public static int AIM_CONFIRM_FRAMES = 5;       // must stay aimed for this many fresh camera frames in a row
    public static double AIM_TIMEOUT_SEC = 4.0;     // can't confirm the aim by then? don't shoot
    public static double HOLD_TOLERANCE_DEG = 2.5;  // while shooting, a little looser so it doesn't stop on every wobble
    public static double LOST_TAG_GRACE_SEC = 0.3;  // while shooting, the tag can drop out this long before we pause
    // Drivetrain aiming (only used when there's no turret)
    public static double AIM_TURN_KP = 0.02;        // same as the TeleOp auto-align
    public static double AIM_MAX_TURN = 0.35;
    public static double AIM_MIN_TURN = 0.10;       // smallest power that actually turns the robot (0.07 got stuck in the sim)
    public static double UNDO_TURN_KP = 0.2;        // turning back before parking: power per inch of wheel travel left
    public static double UNDO_TURN_POWER = 0.25;    // rough timed turn back, only if there's no IMU and no encoders

    // ---------- Turret (Limelight is on the chassis, turret aims) ----------
    public static boolean USE_TURRET = true;        // if there's no "Turret" motor in the config we aim with the drivetrain
    public static double TURRET_TICKS_PER_DEG = (384.5 * (75.0 / 25.0)) / 360.0; // 435 rpm motor, 75:25 gears
    public static double TURRET_MAX_DEG = 65.0;
    // Set to -1 if the turret turns AWAY from the tag. The code can't tell on its own, so check it by eye.
    public static double TURRET_SIGN = 1.0;
    public static double TURRET_POWER = 0.35;
    public static double TURRET_HOME_SEC = 1.5;     // time to turn the turret back to straight ahead at the end

    // ---------- Shooter ----------
    public static double SHOOT_RPM = 2300;          // gamepad2 dpad right preset in TeleOp
    public static boolean SPIN_UP_WHILE_DRIVING = true;
    public static double SPINUP_TOLERANCE = 0.05;   // "at speed" = within 5%
    public static double FEED_TOLERANCE = 0.10;     // keep feeding while within 10%, pause if it drops more
    public static double SPINUP_TIMEOUT_SEC = 2.5;  // if it never gets to speed, shoot anyway after this
    public static double FEED_TIME_SEC = 2.5;       // total feeding time for the preloads
    public static double SHOOT_MAX_SEC = 5.0;       // never spend longer than this feeding
    public static double FEED_POWER = 1.0;          // intake + transfer while shooting (right trigger in TeleOp)
    // Flap: 0 blocks balls, 0.3 lets them into the flywheel. Closed the whole auto except while shooting.
    public static double FLAP_CLOSED = 0.0;         // gamepad2 A in TeleOp
    public static double FLAP_OPEN = 0.3;           // gamepad2 B in TeleOp
    public static double FLAP_OPEN_WAIT_SEC = 0.2;  // give the servo time to open before feeding
    public static double RAMP_POSITION = 0.8;       // same as TeleOp init
    // ADRC numbers copied from EncoderDriveTrain
    public static double ADRC_B0 = 4000.0;
    public static double ADRC_OMEGA_O = 40.0;
    public static double ADRC_OMEGA_C = 10.0;

    // ---------- IMU (optional) ----------
    // Turn this on to keep the robot straight while it drives and strafes.
    // Set the hub direction first or the robot will spin in circles.
    public static boolean USE_IMU = false;
    public static RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO =
            RevHubOrientationOnRobot.LogoFacingDirection.UP;
    public static RevHubOrientationOnRobot.UsbFacingDirection HUB_USB =
            RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;
    public static double HEADING_KP = 0.02;
    public static double HEADING_MAX_TURN = 0.3;

    // =====================================================================
    // Hardware and state
    // =====================================================================
    private DcMotorEx frontLeft, frontRight, backLeft, backRight;
    private DcMotor intake, transfer;
    private DcMotorEx shooter;
    private DcMotorEx turret;      // null if it's not in the config or USE_TURRET is false
    private Servo flap, ramp;
    private Limelight3A limelight; // null if it isn't plugged in / configured
    private IMU imu;               // null unless USE_IMU is on

    private ADRC_driver shooterAdrc;
    private boolean shooterOn = false;

    private final ElapsedTime matchTimer = new ElapsedTime();
    private long lastLoopNanos;
    private String phase = "init";
    private String result = "-";

    // vision
    private boolean tagVisible = false;
    private boolean newFrame = false;    // true if this loop got a new camera frame
    private int tagId = -1;
    private double tagTx = 0;            // plain Limelight angle to the CELL
    private double tagAimDeg = 0;        // angle the turret should point (3D corrected if USE_3D_AIM)
    private double tagDistM = Double.NaN;
    private int tagFrames = 0;           // fresh frames in a row with our tag in them
    private int tagsInCell = 0;
    private long lastFrameNanos = 0;
    private long lastSeenNanos = 0;

    // aiming
    private double turretTargetDeg = 0;
    private boolean aimOk = false;
    private int aimFrames = 0;           // fresh frames in a row on target
    private double holdHeading = 0;

    // drive encoders
    private boolean encodersOk = false;  // true while the drive encoders are on and counting
    private String driveMode = "time";
    private double strafeOutIn = 0;      // how far we strafed out (wheel inches), so we can come back
    private double strafeOutSec = 0;     // same, in seconds, if the encoders aren't working
    private double turnAtAimStart = 0;   // wheel turn reading before aiming, so we can turn back
    private double aimTurnSec = 0;       // (turn power x seconds) while aiming, for the rough timed turn back
    private double lastDt = 0;
    private double strafePower = 0;      // strafe power we ended up using (it goes up if the wheels stall)
    private String allTagsSeen = "none"; // every tag ID the camera sees right now, even ones we ignore
    private final java.util.TreeSet<Integer> idsThisRun = new java.util.TreeSet<>();   // every ID seen since START

    // =====================================================================
    // Main
    // =====================================================================
    @Override
    public void runOpMode() {
        initHardware();

        // Show what the camera sees during INIT so you can check it before the match.
        while (opModeInInit()) {
            updateVision();
            telemetry.addData("Alliance", isRed() ? "RED" : "BLUE");
            telemetry.addData("Limelight", limelight != null ? "ok" : "MISSING (won't shoot)");
            telemetry.addData("Aim with", turret != null ? "turret" : "drivetrain");
            telemetry.addData("IMU", imu != null ? "on" : "off");
            telemetry.addData("Drive", "%s | forward %.1f in | strafe %.1f in",
                    USE_DRIVE_ENCODERS ? "encoders" : "time", forwardInches(), strafeInches());
            telemetry.addData("Wheel ticks", wheelTicksText());
            telemetry.addData("Calibrate", "push the robot forward exactly 24 in, then DRIVE_TICKS_PER_IN = %.1f (now %.1f)",
                    avgWheelTicks() / 24.0, DRIVE_TICKS_PER_IN);
            telemetry.addData("Forward / park", "%.1f in forward | park %s", FORWARD_IN, PARK_ENABLED ? "ON" : "OFF");
            telemetry.addData("Practice tags", ACCEPT_PRACTICE_TAGS ? "1, 2, 3 count (turn off for competition)" : "off");
            addTagTelemetry();
            telemetry.update();
        }
        if (isStopRequested()) {
            stopEverything();
            return;
        }

        matchTimer.reset();
        lastLoopNanos = System.nanoTime();
        shooterAdrc.reset(shooter.getVelocity());
        if (turret != null) turret.setPower(TURRET_POWER);
        if (imu != null) {
            imu.resetYaw();
            holdHeading = 0;
        }

        resetDriveEncoders();
        encodersOk = USE_DRIVE_ENCODERS;
        driveMode = encodersOk ? "encoders" : "time";

        // 1. Drive forward. Spin up on the way.
        shooterOn = SPIN_UP_WHILE_DRIVING;
        phase = "drive forward";
        moveInches(FORWARD_POWER, 0, FORWARD_IN, FORWARD_SEC);
        pause(SETTLE_SEC);

        // 2. Strafe until we see our HIVE tag.
        if (!strafeUntilTag()) {
            result = "never saw our tag, didn't shoot";
        } else {
            // 3. Aim and confirm.
            phase = "aim";
            if (!aimAndConfirm()) {
                result = "couldn't confirm the aim, didn't shoot";
            } else {
                // 4. Shoot the preloads.
                phase = "shoot (preloads)";
                boolean fed = shoot();
                if (timeToPark()) result = "ran out of time while shooting, went to park";
                else result = fed ? "shot the preloads" : "aimed, but never fed a ball";
            }
        }
        if (timeToPark() && !result.startsWith("ran out")) result += " (hit PARK_BY_SEC)";

        // 5. Park if it's turned on (the turret swings back to straight ahead on the way), then stop.
        if (PARK_ENABLED) park();
        finish();
    }

    // =====================================================================
    // Big steps
    // =====================================================================

    /** Strafe sideways until our tag shows up in FRAMES_TO_DETECT fresh frames in a row. */
    private boolean strafeUntilTag() {
        if (limelight == null) return false;

        phase = "strafe to find tag";
        double side = isRed() ? 1 : -1;
        double startIn = strafeInches();
        tagFrames = 0;
        ElapsedTime t = new ElapsedTime();
        boolean found = false;
        strafePower = STRAFE_POWER;
        double lastIn = startIn;
        ElapsedTime rampT = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < MAX_STRAFE_SEC && !timeToPark()) {
            updateAll();
            if (t.seconds() >= MIN_STRAFE_SEC && tagFrames >= FRAMES_TO_DETECT) {
                found = true;
                break;
            }
            if (encodersOk && Math.abs(strafeInches() - startIn) >= MAX_STRAFE_IN) break;   // went far enough, give up

            // Wheels barely turning? Push harder. Checked every quarter second, after it's had time to get going.
            if (encodersOk && rampT.seconds() >= 0.25) {
                double wheelSpeed = Math.abs(strafeInches() - lastIn) / rampT.seconds();
                if (t.seconds() > 0.4 && wheelSpeed < STRAFE_MIN_SPEED_IPS) {
                    strafePower = Math.min(STRAFE_MAX_POWER, strafePower + 0.1);
                }
                lastIn = strafeInches();
                rampT.reset();
            }
            drive(0, side * strafePower, 0);
        }
        strafeOutSec = t.seconds();
        stopDrive();
        pause(SETTLE_SEC);
        strafeOutIn = Math.abs(strafeInches() - startIn);   // measured after it stops, so the coast counts too
        if (found || tagFrames >= FRAMES_TO_DETECT) return true;

        // Didn't see it while moving. Sitting still gives the camera one more clean look.
        phase = "last look (still)";
        t.reset();
        while (opModeIsActive() && t.seconds() < LAST_LOOK_SEC && !timeToPark()) {
            updateAll();
            if (tagFrames >= FRAMES_TO_DETECT) return true;
        }
        return false;
    }

    /**
     * Point at the tag and wait until the aim has stayed on target for AIM_CONFIRM_FRAMES fresh camera frames in a row.
     * If the tag drops out, the count starts over. Returns false if it can't confirm in AIM_TIMEOUT_SEC.
     */
    private boolean aimAndConfirm() {
        ElapsedTime t = new ElapsedTime();
        aimFrames = 0;
        turnAtAimStart = turnInches();
        while (opModeIsActive() && t.seconds() < AIM_TIMEOUT_SEC && !timeToPark()) {
            updateAll();
            if (!tagVisible) {   // lost it, hold still and start counting again
                stopDrive();
                aimFrames = 0;
                continue;
            }
            boolean onTarget = steerAim(AIM_TOLERANCE_DEG);
            if (!onTarget) {
                aimFrames = 0;
            } else if (newFrame) {
                aimFrames++;
            }
            if (aimFrames >= AIM_CONFIRM_FRAMES) {
                stopDrive();
                aimOk = true;
                return true;
            }
        }
        stopDrive();
        return false;
    }

    /**
     * Wait for the flywheel, open the flap, then feed. Balls only go in while the flywheel is at speed AND
     * we're still aimed at the tag. Closes the flap again at the end. Returns true if we fed at all.
     */
    private boolean shoot() {
        shooterOn = true;
        stopDrive();

        // Wait for the flywheel. Keep aiming while we wait.
        ElapsedTime t = new ElapsedTime();
        boolean reachedSpeed = false;
        while (opModeIsActive() && t.seconds() < SPINUP_TIMEOUT_SEC && !timeToPark()) {
            updateAll();
            stillAimed();
            if (shooterNear(SPINUP_TOLERANCE)) {
                reachedSpeed = true;
                break;
            }
        }

        // Open the flap and give the servo a moment to move.
        flap.setPosition(FLAP_OPEN);
        t.reset();
        while (opModeIsActive() && t.seconds() < FLAP_OPEN_WAIT_SEC) {
            updateAll();
            stillAimed();
        }

        // Feed. Pause if the flywheel drops (so it can recover between balls) or if the aim slips.
        // If the flywheel never got up to speed, don't wait on it.
        double fedSec = 0;
        boolean feeding = false;
        long last = System.nanoTime();
        t.reset();
        while (opModeIsActive() && fedSec < FEED_TIME_SEC && t.seconds() < SHOOT_MAX_SEC && !timeToPark()) {
            long now = System.nanoTime();
            if (feeding) fedSec += (now - last) / 1e9;
            last = now;

            updateAll();
            boolean aimed = stillAimed();
            boolean atSpeed = !reachedSpeed || shooterNear(FEED_TOLERANCE);
            feeding = aimed && atSpeed;
            setFeed(feeding ? FEED_POWER : 0);
        }
        setFeed(0);
        flap.setPosition(FLAP_CLOSED);
        return fedSec > 0;
    }

    /**
     * Strafe back the same distance we went out, then drive forward into the parking spot.
     * Both moves use the drive encoders (or time if they aren't working). The turret swings home on the way.
     */
    private void park() {
        shooterOn = false;
        setFeed(0);
        flap.setPosition(FLAP_CLOSED);
        setTurretDeg(0);   // turret turns back to center while we drive

        undoAimTurn();

        phase = "strafe back";
        double side = isRed() ? 1 : -1;
        double back = Math.max(STRAFE_POWER, strafePower);   // same power that actually moved us on the way out
        moveInches(0, -side * back, strafeOutIn * PARK_RETURN_SCALE, strafeOutSec * PARK_RETURN_SCALE);
        pause(SETTLE_SEC);

        phase = "park";
        moveInches(PARK_POWER, 0, PARK_FORWARD_IN, PARK_FORWARD_SEC);
    }

    /**
     * If the robot turned to aim (no turret), turn back to where it was pointing, so the park moves go the right way.
     * Uses the IMU if it's on, otherwise the drive encoders.
     */
    private void undoAimTurn() {
        if (turret != null) return;   // the turret aimed, the robot never turned
        phase = "turn back";
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < 1.5) {
            updateAll();
            double turn;
            if (imu != null) {
                double err = AngleUnit.normalizeDegrees(holdHeading - yawDeg());   // + means turn counterclockwise
                if (Math.abs(err) < 1.5) break;
                turn = clamp(-HEADING_KP * err, -HEADING_MAX_TURN, HEADING_MAX_TURN);
            } else if (encodersOk) {
                double err = turnAtAimStart - turnInches();   // + means turn clockwise
                if (Math.abs(err) < 0.2) break;
                turn = clamp(UNDO_TURN_KP * err, -0.3, 0.3);
            } else {
                // No IMU and no encoders: turn back by time. Rough, but better than parking crooked.
                double sec = Math.abs(aimTurnSec) / UNDO_TURN_POWER;
                ElapsedTime tt = new ElapsedTime();
                while (opModeIsActive() && tt.seconds() < sec) {
                    updateAll();
                    setDrive(0, 0, -Math.signum(aimTurnSec) * UNDO_TURN_POWER);
                }
                break;
            }
            if (Math.abs(turn) < AIM_MIN_TURN) turn = Math.signum(turn) * AIM_MIN_TURN;
            setDrive(0, 0, turn);
        }
        stopDrive();
        pause(SETTLE_SEC);
    }

    /** Shooter and feed off, flap closed, turret back to straight ahead so TeleOp starts zeroed right. */
    private void finish() {
        phase = "turret home";
        shooterOn = false;
        setFeed(0);
        flap.setPosition(FLAP_CLOSED);
        stopDrive();
        if (turret != null) {
            setTurretDeg(0);
            ElapsedTime t = new ElapsedTime();
            // Wait until it's at center AND stopped, so it doesn't coast past center when the auto ends.
            int stillLoops = 0;
            while (opModeIsActive() && t.seconds() < TURRET_HOME_SEC && stillLoops < 5) {
                updateAll();
                boolean settled = Math.abs(turretDeg()) <= 1.0
                        && Math.abs(turret.getVelocity()) < 2.0 * TURRET_TICKS_PER_DEG;   // under 2 deg/s
                stillLoops = settled ? stillLoops + 1 : 0;
            }
        }
        phase = "done";
        updateAll();
        stopEverything();
    }

    // =====================================================================
    // Aiming
    // =====================================================================

    /**
     * Move the turret (or the robot) toward the tag. Returns true if we're on target right now.
     * The Limelight is on the chassis, so the tag angle is "where the turret should point".
     */
    private boolean steerAim(double toleranceDeg) {
        double err = tagAimDeg - TX_OFFSET_DEG;
        if (turret != null) {
            double want = TURRET_SIGN * err;
            setTurretDeg(want);   // clamps to +/- TURRET_MAX_DEG
            return Math.abs(want) <= TURRET_MAX_DEG && Math.abs(turretDeg() - want) <= toleranceDeg;
        }
        if (Math.abs(err) <= toleranceDeg) {
            stopDrive();
            return true;
        }
        // tag to the right (positive tx) = turn clockwise, same as the TeleOp
        double turn = clamp(AIM_TURN_KP * err, -AIM_MAX_TURN, AIM_MAX_TURN);
        if (Math.abs(turn) < AIM_MIN_TURN) turn = Math.signum(turn) * AIM_MIN_TURN;
        setDrive(0, 0, turn);
        aimTurnSec += turn * lastDt;
        return false;
    }

    /** While shooting: keep aiming. A short tag dropout is OK, a long one means "not aimed". */
    private boolean stillAimed() {
        if (tagVisible) {
            aimOk = steerAim(HOLD_TOLERANCE_DEG);
        } else {
            stopDrive();
            if ((System.nanoTime() - lastSeenNanos) / 1e9 > LOST_TAG_GRACE_SEC) aimOk = false;
        }
        return aimOk;
    }

    // =====================================================================
    // Driving
    // =====================================================================

    /**
     * Drive straight (fwd) or sideways (strafe) for this many inches with the drive encoders, slowing down at the end.
     * If the encoders aren't working, it drives for fallbackSec instead. If the wheels haven't counted after
     * ENCODER_CHECK_SEC with power on, we decide the encoders aren't working and use time for the rest of the auto.
     */
    private void moveInches(double fwd, double strafe, double inches, double fallbackSec) {
        if (!encodersOk) {
            timedDrive(fwd, strafe, fallbackSec);
            return;
        }
        if (inches <= 0.25) return;
        boolean sideways = strafe != 0;
        double power = Math.max(Math.abs(fwd), Math.abs(strafe));
        double start = sideways ? strafeInches() : forwardInches();
        double maxSec = inches / 8.0 + 1.0;   // safety stop if something goes wrong
        double lastDone = 0;
        ElapsedTime sinceProgress = new ElapsedTime();
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < maxSec) {
            updateAll();
            double done = Math.abs((sideways ? strafeInches() : forwardInches()) - start);
            double left = inches - done;
            if (left <= 0) break;
            if (done > lastDone + 0.1) {
                lastDone = done;
                sinceProgress.reset();
            }
            if (left < 1.5 && sinceProgress.seconds() > 0.3) break;   // stuck just short of the target, close enough
            // Even a short move counts a little by ENCODER_CHECK_SEC. Checking short moves too keeps a dead
            // encoder from driving us way too far.
            if (inches > 1.5 && t.seconds() > ENCODER_CHECK_SEC && done < 0.3) {
                // Power is on but the wheels say we haven't moved. Use time for the rest of the auto.
                encodersOk = false;
                driveMode = "time (encoders not counting)";
                timedDrive(fwd, strafe, Math.max(0, fallbackSec - t.seconds()));
                break;
            }
            double scale = 1.0;
            if (left < SLOW_DOWN_IN) scale = Math.max(MIN_DRIVE_POWER, power * left / SLOW_DOWN_IN) / power;
            drive(fwd * scale, strafe * scale, 0);
        }
        stopDrive();
    }

    private void resetDriveEncoders() {
        for (DcMotorEx m : new DcMotorEx[]{frontLeft, frontRight, backLeft, backRight}) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // we set power ourselves but can still read the encoder
        }
    }

    /** How far forward the wheels have rolled, in inches (average of all 4). */
    private double forwardInches() {
        double t = frontLeft.getCurrentPosition() + frontRight.getCurrentPosition()
                + backLeft.getCurrentPosition() + backRight.getCurrentPosition();
        return t / 4.0 / DRIVE_TICKS_PER_IN;
    }

    /** How far right the wheels say we strafed, in inches (mecanum math). Wheels slip when strafing, so it reads a bit high. */
    private double strafeInches() {
        double t = frontLeft.getCurrentPosition() - frontRight.getCurrentPosition()
                - backLeft.getCurrentPosition() + backRight.getCurrentPosition();
        return t / 4.0 / DRIVE_TICKS_PER_IN * STRAFE_SIGN;
    }

    /** Average of the 4 wheel encoders (for the calibration readout). */
    private double avgWheelTicks() {
        return (frontLeft.getCurrentPosition() + frontRight.getCurrentPosition()
                + backLeft.getCurrentPosition() + backRight.getCurrentPosition()) / 4.0;
    }

    /** Raw ticks for each wheel. If one stays at 0 while the others count, that encoder wire is loose. */
    private String wheelTicksText() {
        return "FL " + frontLeft.getCurrentPosition() + " | FR " + frontRight.getCurrentPosition()
                + " | BL " + backLeft.getCurrentPosition() + " | BR " + backRight.getCurrentPosition();
    }

    /** How far the wheels say we turned clockwise, in inches of wheel travel. */
    private double turnInches() {
        double t = frontLeft.getCurrentPosition() - frontRight.getCurrentPosition()
                + backLeft.getCurrentPosition() - backRight.getCurrentPosition();
        return t / 4.0 / DRIVE_TICKS_PER_IN;
    }

    /** Drive at these powers for sec seconds. */
    private void timedDrive(double fwd, double strafe, double sec) {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < sec) {
            updateAll();
            drive(fwd, strafe, 0);
        }
        stopDrive();
    }

    /** Like setDrive, but if the IMU is on and we're not turning, it also holds our heading. */
    private void drive(double fwd, double strafe, double turn) {
        if (imu != null && turn == 0) {
            double err = AngleUnit.normalizeDegrees(holdHeading - yawDeg());   // + means we need to turn counterclockwise
            turn = clamp(-HEADING_KP * err, -HEADING_MAX_TURN, HEADING_MAX_TURN);
        }
        setDrive(fwd, strafe, turn);
    }

    /** Stop and keep everything updated for sec seconds. */
    private void pause(double sec) {
        stopDrive();
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < sec) {
            updateAll();
        }
    }

    /** Same mecanum math as the TeleOp. turn > 0 = clockwise, strafe > 0 = right. */
    private void setDrive(double fwd, double strafe, double turn) {
        strafe *= STRAFE_SIGN;
        double fl = fwd + turn + strafe;
        double fr = fwd - turn - strafe;
        double bl = fwd + turn - strafe;
        double br = fwd - turn + strafe;
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                Math.max(Math.abs(bl), Math.abs(br))));
        frontLeft.setPower(fl / max);
        frontRight.setPower(fr / max);
        backLeft.setPower(bl / max);
        backRight.setPower(br / max);
    }

    private void stopDrive() {
        setDrive(0, 0, 0);
    }

    // =====================================================================
    // Mechanisms
    // =====================================================================

    /** Intake + transfer together, like holding right trigger in TeleOp. */
    private void setFeed(double power) {
        intake.setPower(power);
        transfer.setPower(power);
    }

    private double targetTicksPerSec() {
        return (SHOOT_RPM / 60.0) * 28.0;   // same conversion as EncoderDriveTrain
    }

    private boolean shooterNear(double tolerance) {
        double target = targetTicksPerSec();
        return Math.abs(shooter.getVelocity() - target) <= target * tolerance;
    }

    private void updateShooter(double dt) {
        double vel = shooter.getVelocity();
        if (shooterOn) {
            shooter.setPower(shooterAdrc.calculate(targetTicksPerSec(), vel, dt));
        } else {
            shooter.setPower(0);
            shooterAdrc.reset(vel);   // stops windup while it's off
        }
    }

    private void setTurretDeg(double deg) {
        if (turret == null) return;
        turretTargetDeg = clamp(deg, -TURRET_MAX_DEG, TURRET_MAX_DEG);
        turret.setTargetPosition((int) Math.round(turretTargetDeg * TURRET_TICKS_PER_DEG));
    }

    private double turretDeg() {
        return turret == null ? 0 : turret.getCurrentPosition() / TURRET_TICKS_PER_DEG;
    }

    // =====================================================================
    // Vision
    // =====================================================================

    /**
     * Finds the closest one of OUR tags in the latest Limelight result, then aims at the middle of its CELL.
     * Each CELL has a sticker with 4 tags (30-33, 34-37, ...), so we average the tx of every tag we can see
     * from that same sticker. Aiming at one corner tag was about 4 degrees off in the sim.
     */
    private void updateVision() {
        boolean seen = false;
        newFrame = false;
        allTagsSeen = "none";

        if (limelight != null) {
            LLResult res = limelight.getLatestResult();
            if (res != null && res.isValid() && res.getStaleness() <= MAX_RESULT_AGE_MS) {
                long stamp = res.getControlHubTimeStampNanos();
                newFrame = stamp != lastFrameNanos;
                lastFrameNanos = stamp;

                // every tag the camera sees, so you can tell "camera sees nothing" from "sees a tag we ignore"
                StringBuilder ids = new StringBuilder();
                for (LLResultTypes.FiducialResult fr : res.getFiducialResults()) {
                    int id = fr.getFiducialId();
                    if (ids.length() > 0) ids.append(", ");
                    ids.append(id).append(isOurTag(id) ? "" : " (ignored)");
                    if (opModeIsActive()) idsThisRun.add(id);
                }
                if (ids.length() > 0) allTagsSeen = ids.toString();

                // 1. closest of our tags
                double bestRank = Double.MAX_VALUE;
                for (LLResultTypes.FiducialResult fr : res.getFiducialResults()) {
                    int id = fr.getFiducialId();
                    if (!isOurTag(id)) continue;
                    double d = distanceMeters(fr);
                    double rank = Double.isNaN(d) ? 1e6 : d;   // unknown distance loses to a known one
                    if (!seen || rank < bestRank) {
                        seen = true;
                        bestRank = rank;
                        tagId = id;
                        tagTx = fr.getTargetXDegrees();
                        tagDistM = d;
                    }
                }

                // 2. average every visible tag on that same 4-tag sticker (or just that one tag)
                if (seen) {
                    boolean wholeCell = AIM_AT_CELL_CENTER && tagId >= 30 && tagId <= 45;
                    int cell = (tagId - 30) / 4;
                    double sumTx = 0, sx = 0, sy = 0, sz = 0;
                    int count = 0, withPose = 0;
                    for (LLResultTypes.FiducialResult fr : res.getFiducialResults()) {
                        int id = fr.getFiducialId();
                        boolean use = wholeCell ? (id >= 30 && id <= 45 && (id - 30) / 4 == cell) : id == tagId;
                        if (!use) continue;
                        sumTx += fr.getTargetXDegrees();
                        count++;
                        Position p = cameraSpaceInches(fr);
                        if (p != null) {
                            sx += p.x;
                            sy += p.y;
                            sz += p.z;
                            withPose++;
                        }
                    }
                    tagTx = sumTx / count;
                    tagsInCell = count;
                    tagAimDeg = (USE_3D_AIM && withPose > 0)
                            ? turretAngleDeg(sx / withPose, sy / withPose, sz / withPose)
                            : tagTx;
                }
            }
        }

        tagVisible = seen;
        if (!seen) {
            tagFrames = 0;
        } else {
            lastSeenNanos = System.nanoTime();
            if (newFrame) tagFrames++;   // only count fresh camera frames, not the same frame read twice
        }
    }

    private boolean isOurTag(int id) {
        if (ACCEPT_PRACTICE_TAGS) {
            for (int allowed : PRACTICE_TAG_IDS) {
                if (allowed == id) return true;
            }
        }
        int[] ids = isRed() ? RED_TAG_IDS : BLUE_TAG_IDS;
        if (ids.length == 0) return true;
        for (int allowed : ids) {
            if (allowed == id) return true;
        }
        return false;
    }

    /** Straight-line camera-to-tag distance, same as LimelightAprilTagAdjusting. NaN if unknown. */
    private double distanceMeters(LLResultTypes.FiducialResult fr) {
        Position p = cameraSpaceInches(fr);
        if (p == null) return Double.NaN;
        return Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z) * 0.0254;
    }

    /** Tag position from the camera in inches. Limelight camera space: x right, y down, z straight out of the lens. */
    private Position cameraSpaceInches(LLResultTypes.FiducialResult fr) {
        try {
            Pose3D pose = fr.getTargetPoseCameraSpace();
            if (pose == null || pose.getPosition() == null) return null;
            Position p = pose.getPosition().toUnit(DistanceUnit.INCH);
            if (p.z <= 0 || Double.isNaN(p.x) || Double.isNaN(p.z)) return null;
            return p;
        } catch (Exception e) {
            return null;
        }
    }

    /**
     * Angle (degrees, + = right) from the turret's center to a point the camera sees.
     * First undo the camera's upward tilt to get the flat forward distance, then shift from the camera to the turret.
     */
    private double turretAngleDeg(double x, double yDown, double z) {
        double pitch = Math.toRadians(CAM_PITCH_DEG);
        double forward = z * Math.cos(pitch) + yDown * Math.sin(pitch) + CAM_FWD_IN;
        double right = x + CAM_RIGHT_IN;
        return Math.toDegrees(Math.atan2(right, forward));
    }

    // =====================================================================
    // Loop stuff
    // =====================================================================

    /** Call this every loop: shooter control, camera, telemetry. */
    private void updateAll() {
        long now = System.nanoTime();
        double dt = (now - lastLoopNanos) / 1e9;
        lastLoopNanos = now;
        lastDt = dt;

        updateShooter(dt);
        updateVision();

        telemetry.addData("Phase", phase);
        telemetry.addData("Result", result);
        telemetry.addData("Time", "%.1f s", matchTimer.seconds());
        telemetry.addData("Drive", "%s | forward %.1f in | strafe %.1f in | strafed out %.1f in",
                driveMode, forwardInches(), strafeInches(), strafeOutIn);
        telemetry.addData("Strafe power", "%.2f (starts %.2f, max %.2f)", strafePower, STRAFE_POWER, STRAFE_MAX_POWER);
        telemetry.addData("Wheel ticks", wheelTicksText());
        addTagTelemetry();
        telemetry.addData("Aim", "%s | confirmed frames %d/%d", aimOk ? "ON TARGET" : "not yet",
                aimFrames, AIM_CONFIRM_FRAMES);
        telemetry.addData("Shooter", "%s | target %.0f | actual %.0f ticks/s",
                shooterOn ? "ON" : "off", targetTicksPerSec(), shooter.getVelocity());
        telemetry.addData("Flap", "%.2f", flap.getPosition());
        if (turret != null) {
            telemetry.addData("Turret", "%.1f deg (target %.1f)", turretDeg(), turretTargetDeg);
        }
        if (imu != null) telemetry.addData("Heading", "%.1f (hold %.1f)", yawDeg(), holdHeading);
        telemetry.update();
    }

    private void addTagTelemetry() {
        if (tagVisible) {
            telemetry.addData("Tag", "ID %d (%d on sticker) | tx %.1f | aim %.1f deg | %.2f m | frames %d",
                    tagId, tagsInCell, tagTx, tagAimDeg, tagDistM, tagFrames);
        } else {
            telemetry.addData("Tag", "none of ours");
        }
        telemetry.addData("Camera sees", allTagsSeen);
        if (opModeIsActive()) telemetry.addData("Tag IDs seen this run", idsThisRun.isEmpty() ? "none" : idsThisRun.toString());
    }

    private boolean timeToPark() {
        return matchTimer.seconds() >= PARK_BY_SEC;
    }

    private double yawDeg() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    private static double clamp(double v, double min, double max) {
        return Math.max(min, Math.min(max, v));
    }

    private void stopEverything() {
        stopDrive();
        shooterOn = false;
        shooter.setPower(0);
        setFeed(0);
        if (limelight != null) limelight.stop();
    }

    // =====================================================================
    // Init (same names and directions as EncoderDriveTrain)
    // =====================================================================
    private void initHardware() {
        intake = hardwareMap.get(DcMotor.class, "Intake");
        transfer = hardwareMap.get(DcMotor.class, "Transfer");
        shooter = hardwareMap.get(DcMotorEx.class, "Shooter");
        ramp = hardwareMap.get(Servo.class, "Ramp");
        flap = hardwareMap.get(Servo.class, "Flap");

        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        frontLeft = hardwareMap.get(DcMotorEx.class, "FL");
        frontRight = hardwareMap.get(DcMotorEx.class, "FR");
        backLeft = hardwareMap.get(DcMotorEx.class, "BL");
        backRight = hardwareMap.get(DcMotorEx.class, "BR");
        DcMotorEx[] wheels = {frontLeft, frontRight, backLeft, backRight};
        for (DcMotorEx m : wheels) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        ramp.setPosition(RAMP_POSITION);
        flap.setPosition(FLAP_CLOSED);   // closed at INIT so preloads can't roll into the flywheel

        // Turret: must start pointing straight forward, because we zero the encoder here.
        turret = USE_TURRET ? hardwareMap.tryGet(DcMotorEx.class, "Turret") : null;
        if (turret != null) {
            turret.setDirection(DcMotorSimple.Direction.FORWARD);
            turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            turret.setTargetPosition(0);
            turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            turret.setPower(0);   // no power until start
            turretTargetDeg = 0;
        }

        // Limelight: if it's missing, the auto still runs but won't shoot.
        try {
            limelight = hardwareMap.tryGet(Limelight3A.class, "limelight");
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

        shooterAdrc = new ADRC_driver(ADRC_B0, ADRC_OMEGA_O, ADRC_OMEGA_C);
    }
}
