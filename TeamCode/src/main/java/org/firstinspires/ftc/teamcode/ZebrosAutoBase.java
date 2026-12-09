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
 * Zebros 30415 BIOBUZZ auto. Simple version.
 *
 * We don't have odometry, so we use the HIVE AprilTag to find our shooting spot.
 *
 * The plan:
 *   1. Strafe RIGHT (BLUE: left) until the Limelight confirms our HIVE tag
 *   2. Aim at the tag and confirm we're on target
 *   3. Shoot the preloaded balls
 *   4. Strafe back LEFT (BLUE: right) the same amount we strafed out
 *   5. Drive forward to park
 * If we never see the tag, we don't shoot. We still go back and park.
 *
 * The flywheel spins up while we strafe, so it's ready when we stop.
 * The flap stays closed (0) the whole time except while shooting (0.3).
 *
 * Every number you'll want to tune is in the TUNING section right below.
 * The extra options (IMU, encoders, stop when centered) are OFF by default.
 * Turn them on one at a time on the practice field. See sim/STRATEGY.md for why they help.
 */
public abstract class ZebrosAutoBase extends LinearOpMode {

    /** true for RED, false for BLUE. Set by ZebrosAutoRed / ZebrosAutoBlue. */
    protected abstract boolean isRed();

    // =====================================================================
    // TUNING
    // =====================================================================

    // ---------- Driving ----------
    public static boolean MIRROR_FOR_BLUE = true;   // BLUE strafes left to find the HIVE. Set false if BLUE also goes right.
    public static double STRAFE_SIGN = 1.0;         // flip to -1 if "strafe right" actually goes left

    // Optional short drive forward before strafing. 0 = no forward move (our plan).
    // Use it only if the camera can't see the HIVE tags from the starting line.
    public static double START_FORWARD_POWER = 0.40;
    public static double START_FORWARD_SEC = 0.0;

    // Step 1: strafe until we see the tag
    public static double STRAFE_POWER = 0.35;       // slow enough that the camera can catch the tag
    public static double STRAFE_MAX_SEC = 3.0;      // never strafe longer than this looking for it
    public static double FINAL_LOOK_SEC = 0.8;      // hit the max without a tag? sit still and look this long
    // false = stop as soon as the tag is confirmed (our plan).
    // true  = keep strafing until the tag is near the middle of the camera view. Better shot spot.
    public static boolean STOP_WHEN_CENTERED = false;
    public static double CENTER_WINDOW_DEG = 8.0;   // "near the middle" = tag within this many degrees of center

    // Step 4 + 5: go back and park
    public static double RETURN_SCALE = 1.0;        // 1.0 = strafe back exactly as far as we went. Less = stop short.
    public static double PARK_FORWARD_POWER = 0.40;
    public static double PARK_FORWARD_SEC = 1.0;    // PLACEHOLDER. Time it on a real field.
    public static double STEP_PAUSE_SEC = 0.15;     // short stop between moves so the robot settles

    // ---------- Drive encoders (optional) ----------
    // Only if the encoder wires for all 4 drive motors are plugged in.
    // Then moves are measured in inches, so battery level doesn't change them.
    public static boolean USE_DRIVE_ENCODERS = false;
    public static double DRIVE_TICKS_PER_IN = 537.7 / (Math.PI * 104.0 / 25.4); // goBILDA 312 rpm, 104 mm wheels
    public static double START_FORWARD_IN = 0.0;
    public static double PARK_FORWARD_IN = 18.0;    // PLACEHOLDER. Measure on a real field.

    // ---------- IMU (optional) ----------
    // Keeps the robot pointing straight while it strafes and drives. Strafing tends to twist a mecanum robot.
    // Check the hub direction first: during INIT, turn the robot by hand and make sure "Heading" changes.
    public static boolean USE_IMU = false;
    public static RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO =
            RevHubOrientationOnRobot.LogoFacingDirection.UP;
    public static RevHubOrientationOnRobot.UsbFacingDirection HUB_USB =
            RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;
    public static double HEADING_KP = 0.02;
    public static double HEADING_MAX_TURN = 0.3;

    // ---------- Safety ----------
    public static double PARK_BY_SEC = 25.0;        // stop whatever we're doing and go park

    // ---------- Limelight / AprilTags ----------
    public static int PIPELINE = 0;
    // BIOBUZZ HIVE tags (on the bottom of each CELL, facing down).
    // Your TeleOp turret code uses 1, 2, 3. If you test with those printed tags, add them here.
    // An empty list {} means "any tag counts".
    public static int[] RED_TAG_IDS = {30, 31, 32, 33, 34, 35, 36, 37};
    public static int[] BLUE_TAG_IDS = {38, 39, 40, 41, 42, 43, 44, 45};
    public static boolean AIM_AT_CELL_CENTER = true; // average the 4 tags on a CELL's sticker instead of aiming at one corner
    // Aim fix for a tilted-up camera (optional). The tag's left/right angle (tx) gets less accurate
    // the farther the tag is from the middle of the image, because the camera points up.
    // With this on, we use the tag's 3D position to work out the real angle from the turret.
    // Measure the 3 numbers below first.
    public static boolean AIM_FROM_3D = false;
    public static double CAMERA_PITCH_DEG = 30.0;          // how far the Limelight is tilted up
    public static double CAMERA_FWD_OF_TURRET_IN = 0.0;    // camera lens is this far in front of the turret's spin center
    public static double CAMERA_RIGHT_OF_TURRET_IN = 0.0;  // camera lens is this far right of the turret's spin center
    public static int FRAMES_TO_CONFIRM = 3;        // need the tag in this many new camera frames in a row
    public static long MAX_RESULT_AGE_MS = 250;     // ignore old Limelight results

    // ---------- Aiming ----------
    public static double TX_OFFSET_DEG = 0.0;       // if shots go left/right when "centered", change this
    public static double AIM_TOLERANCE_DEG = 1.5;
    public static int AIM_FRAMES_REQUIRED = 3;      // on target this many loops in a row = aimed
    public static double AIM_TIMEOUT_SEC = 2.0;
    public static boolean SHOOT_IF_AIM_TIMES_OUT = false; // false = only shoot once we've confirmed the aim
    // Drivetrain aiming (only used when there's no turret)
    public static double AIM_TURN_KP = 0.02;        // same as the TeleOp auto-align
    public static double AIM_MAX_TURN = 0.35;
    public static double AIM_MIN_TURN = 0.10;       // smallest power that actually turns the robot (0.07 got stuck in the sim)
    public static double UNDO_TURN_POWER = 0.25;    // turn back after shooting so the drive back lines up

    // ---------- Turret ----------
    public static boolean USE_TURRET = true;        // if there's no "Turret" motor in the config we aim with the drivetrain
    public static boolean CAMERA_ON_TURRET = false; // false = Limelight is on the chassis (our bot)
    public static double TURRET_TICKS_PER_DEG = (384.5 * (75.0 / 25.0)) / 360.0; // 435 rpm motor, 75:25 gears
    public static double TURRET_MAX_DEG = 65.0;
    public static double TURRET_SIGN = 1.0;         // set to -1 if the turret turns away from the tag
    public static double TURRET_POWER = 0.35;
    public static double TURRET_AIM_GAIN = 0.7;     // only used if the camera rides on the turret

    // ---------- Shooter ----------
    public static double SHOOT_RPM = 2300;          // gamepad2 dpad right preset in TeleOp
    public static double SPINUP_TOLERANCE = 0.05;   // "at speed" = within 5%
    public static double FEED_TOLERANCE = 0.10;     // keep feeding while within 10%, pause if it drops more
    public static double SPINUP_TIMEOUT_SEC = 2.5;
    public static double FEED_TIME_SEC = 2.5;       // total feeding time for 4 balls
    public static double SHOOT_MAX_SEC = 4.5;       // never spend longer than this on the volley
    public static double FEED_POWER = 1.0;          // intake + transfer while shooting (right trigger in TeleOp)
    public static boolean SPIN_UP_WHILE_DRIVING = true;
    // Flap: 0 blocks balls, 0.3 lets them into the flywheel.
    public static boolean USE_FLAP_TO_SHOOT = true;
    public static double FLAP_CLOSED = 0.0;         // blocks balls (gamepad2 A in TeleOp)
    public static double FLAP_OPEN = 0.3;           // lets balls through (TeleOp default)
    public static double FLAP_OPEN_WAIT_SEC = 0.2;  // give the servo time to open before feeding
    public static double RAMP_POSITION = 0.8;       // same as TeleOp init
    // ADRC numbers copied from EncoderDriveTrain
    public static double ADRC_B0 = 4000.0;
    public static double ADRC_OMEGA_O = 40.0;
    public static double ADRC_OMEGA_C = 10.0;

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

    // vision
    private boolean tagVisible = false;
    private int tagId = -1;
    private double tagTx = 0;
    private double tagDistM = Double.NaN;
    private int tagFrames = 0;
    private int tagsInCell = 0;
    private long lastFrameNanos = 0;

    // turning / heading
    private double turretTargetDeg = 0;
    private boolean aimHadTarget = false; // true once aim() has pointed at the tag at least once
    private double currentTurn = 0;      // last turn power sent to the drivetrain
    private boolean countTurns = false;  // true while aiming with the drivetrain
    private double turnSeconds = 0;      // (turn power x seconds) from aiming, so we can undo it
    private double holdHeading = 0;      // IMU heading to hold during moves

    // how far we strafed out, so we can come back the same amount
    private double strafeOutSec = 0;     // seconds of strafing at STRAFE_POWER
    private double strafeOutIn = 0;      // inches (encoder mode only)

    /** A condition checked every loop while driving. */
    private interface StopWhen {
        boolean now();
    }

    // =====================================================================
    // Main
    // =====================================================================
    @Override
    public void runOpMode() {
        initHardware();

        // Show what the camera sees during init so you can check it before the match.
        while (opModeInInit()) {
            updateVision();
            telemetry.addData("Alliance", isRed() ? "RED" : "BLUE");
            telemetry.addData("Plan", "strafe %s until tag, shoot, strafe back, park",
                    strafeDir() > 0 ? "RIGHT" : "LEFT");
            telemetry.addData("Limelight", limelight != null ? "ok" : "MISSING (will not shoot)");
            telemetry.addData("Aim with", turret != null ? "turret" : "drivetrain");
            telemetry.addData("IMU", imu != null ? String.format("on | Heading %.1f", yawDeg()) : "off");
            telemetry.addData("Drive encoders", USE_DRIVE_ENCODERS ? "on" : "off");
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
        shooterOn = SPIN_UP_WHILE_DRIVING;   // flywheel spins up while we drive

        // 0. Optional forward move (off by default)
        if (START_FORWARD_SEC > 0 || (USE_DRIVE_ENCODERS && START_FORWARD_IN > 0)) {
            phase = "forward off the wall";
            driveForward(START_FORWARD_POWER, START_FORWARD_SEC, START_FORWARD_IN);
        }

        // 1. Strafe until we see the HIVE tag
        phase = "strafe to find tag";
        boolean seen = strafeUntilTag();

        // 2 + 3. Aim, confirm, shoot
        if (seen && !timeToPark()) {
            phase = "aim";
            boolean aimed = aim();
            // If aiming timed out, only shoot if we're allowed to AND we pointed at the tag at least once.
            if (aimed || (SHOOT_IF_AIM_TIMES_OUT && aimHadTarget)) {
                phase = "shoot (preloads)";
                shoot();
            }
            restoreHeading();
        }

        // 4. Strafe back the same amount
        phase = "strafe back";
        shooterOn = false;
        setFeed(0);
        closeFlap();
        setTurretDeg(0);
        strafeBack();

        // 5. Park
        phase = "park";
        driveForward(PARK_FORWARD_POWER, PARK_FORWARD_SEC, PARK_FORWARD_IN);
        phase = "done";
        stopEverything();
    }

    // =====================================================================
    // Big steps
    // =====================================================================

    /**
     * Strafe toward the HIVE until the tag is confirmed (or centered, if STOP_WHEN_CENTERED).
     * Remembers how far we went so strafeBack() can undo it. Returns true if we saw our tag.
     */
    private boolean strafeUntilTag() {
        if (limelight == null) return false;
        final boolean[] everSeen = {false};

        StopWhen stop = () -> {
            boolean confirmed = tagFrames >= FRAMES_TO_CONFIRM;
            if (confirmed) everSeen[0] = true;
            if (!STOP_WHEN_CENTERED) return confirmed;
            return confirmed && Math.abs(tagTx - TX_OFFSET_DEG) <= CENTER_WINDOW_DEG;
        };

        double startIn = strafeInches();
        double sec = drive(0, STRAFE_POWER * strafeDir(), STRAFE_MAX_SEC, stop);
        strafeOutSec = sec;
        strafeOutIn = strafeInches() - startIn;
        pause(STEP_PAUSE_SEC);

        if (tagFrames >= FRAMES_TO_CONFIRM) return true;
        // Didn't stop on a tag. Sit still for a moment and look (the robot may have coasted into view,
        // or we saw it but never got it centered).
        return lookFor(everSeen[0] ? FINAL_LOOK_SEC + 0.5 : FINAL_LOOK_SEC);
    }

    /** Strafe back the way we came, the same amount (time, or inches with encoders). */
    private void strafeBack() {
        double back = -STRAFE_POWER * strafeDir();
        if (USE_DRIVE_ENCODERS) {
            final double target = strafeInches() - strafeOutIn * RETURN_SCALE;
            final boolean goingNegative = strafeOutIn > 0;
            drive(0, back, STRAFE_MAX_SEC * 1.5 + 0.5,
                    () -> goingNegative ? strafeInches() <= target : strafeInches() >= target);
        } else {
            drive(0, back, strafeOutSec * RETURN_SCALE, null);
        }
        pause(STEP_PAUSE_SEC);
    }

    /** Drive straight forward by time, or by inches when encoders are on. */
    private void driveForward(double power, double sec, double inches) {
        if (USE_DRIVE_ENCODERS) {
            final double target = forwardInches() + inches * Math.signum(power);
            final boolean up = power > 0;
            double maxSec = Math.abs(inches) / 15.0 + 1.0;   // safety stop
            drive(power, 0, maxSec, () -> up ? forwardInches() >= target : forwardInches() <= target);
        } else {
            drive(power, 0, sec, null);
        }
        pause(STEP_PAUSE_SEC);
    }

    // =====================================================================
    // Aim / shoot
    // =====================================================================

    /** Sit still for up to sec seconds. True as soon as the tag is confirmed. */
    private boolean lookFor(double sec) {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < sec && !timeToPark()) {
            updateAll();
            if (tagFrames >= FRAMES_TO_CONFIRM) return true;
            stopDrive();
        }
        return tagFrames >= FRAMES_TO_CONFIRM;
    }

    /** Point at the tag. Uses the turret if we have one, otherwise turns the robot. True once confirmed. */
    private boolean aim() {
        ElapsedTime t = new ElapsedTime();
        int goodLoops = 0;
        aimHadTarget = false;
        countTurns = (turret == null);

        while (opModeIsActive() && t.seconds() < AIM_TIMEOUT_SEC && !timeToPark()) {
            updateAll();

            if (!tagVisible) {   // lost it for a moment, wait for it to come back
                stopDrive();
                goodLoops = 0;
                continue;
            }

            double err = tagTx - TX_OFFSET_DEG;
            boolean onTarget;
            aimHadTarget = true;

            if (turret != null) {
                aimTurret(err);
                onTarget = CAMERA_ON_TURRET
                        ? Math.abs(err) <= AIM_TOLERANCE_DEG
                        : Math.abs(turretDeg() - turretTargetDeg) <= AIM_TOLERANCE_DEG;
            } else {
                onTarget = Math.abs(err) <= AIM_TOLERANCE_DEG;
                double turn = 0;
                if (!onTarget) {
                    // tag to the right (positive tx) = turn clockwise, same as the TeleOp
                    turn = clamp(AIM_TURN_KP * err, -AIM_MAX_TURN, AIM_MAX_TURN);
                    if (Math.abs(turn) < AIM_MIN_TURN) turn = Math.signum(turn) * AIM_MIN_TURN;
                }
                setDrive(0, 0, turn);
            }

            goodLoops = onTarget ? goodLoops + 1 : 0;
            if (goodLoops >= AIM_FRAMES_REQUIRED) {
                stopDrive();
                countTurns = false;
                return true;
            }
        }
        stopDrive();
        countTurns = false;
        return false;
    }

    /**
     * Wait for the flywheel, open the flap, then run intake + transfer until all the balls should be gone.
     * Closes the flap again at the end. Returns true if we fed at all.
     */
    private boolean shoot() {
        shooterOn = true;
        stopDrive();

        // Wait for the flywheel. Keep the turret on the tag while we wait.
        ElapsedTime t = new ElapsedTime();
        boolean reachedSpeed = false;
        while (opModeIsActive() && t.seconds() < SPINUP_TIMEOUT_SEC && !timeToPark()) {
            updateAll();
            keepTurretAimed();
            if (shooterNear(SPINUP_TOLERANCE)) {
                reachedSpeed = true;
                break;
            }
        }
        if (timeToPark() || !opModeIsActive()) return false;

        // Open the flap and give the servo a moment to move.
        if (USE_FLAP_TO_SHOOT) {
            flap.setPosition(FLAP_OPEN);
            t.reset();
            while (opModeIsActive() && t.seconds() < FLAP_OPEN_WAIT_SEC) {
                updateAll();
                keepTurretAimed();
            }
        }

        // Feed. Pause when the flywheel drops so it can recover between balls.
        // If it never got up to speed, don't wait on it, just feed.
        double fedSec = 0;
        boolean feeding = false;
        long last = System.nanoTime();
        t.reset();
        while (opModeIsActive() && fedSec < FEED_TIME_SEC && t.seconds() < SHOOT_MAX_SEC && !timeToPark()) {
            long now = System.nanoTime();
            if (feeding) fedSec += (now - last) / 1e9;
            last = now;

            updateAll();
            keepTurretAimed();
            feeding = !reachedSpeed || shooterNear(FEED_TOLERANCE);
            setFeed(feeding ? FEED_POWER : 0);
        }
        setFeed(0);
        closeFlap();
        return fedSec > 0;
    }

    /**
     * After aiming with the drivetrain, turn back to the heading we had before,
     * so the strafe back and the park still point the right way.
     */
    private void restoreHeading() {
        countTurns = false;
        if (imu != null) {
            turnToHeading(holdHeading);
            turnSeconds = 0;
            return;
        }
        if (Math.abs(turnSeconds) < 0.02) {
            turnSeconds = 0;
            return;
        }
        // Rough undo: same amount of turning, the other way.
        double sec = Math.abs(turnSeconds) / UNDO_TURN_POWER;
        double power = -Math.signum(turnSeconds) * UNDO_TURN_POWER;
        turnSeconds = 0;
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < sec) {
            updateAll();
            setDrive(0, 0, power);
        }
        pause(STEP_PAUSE_SEC);
    }

    // =====================================================================
    // Driving
    // =====================================================================

    /** +1 = strafe right, -1 = strafe left. RED goes right. BLUE goes left (if MIRROR_FOR_BLUE). */
    private double strafeDir() {
        return (isRed() || !MIRROR_FOR_BLUE) ? 1 : -1;
    }

    /**
     * Drive at these powers until stop says so, or maxSec runs out.
     * With the IMU on, it also holds heading. Returns how many seconds we drove.
     */
    private double drive(double fwd, double strafe, double maxSec, StopWhen stop) {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < maxSec && !timeToPark()) {
            updateAll();
            if (stop != null && stop.now()) break;
            double turnCmd = 0;
            if (imu != null) {
                double err = AngleUnit.normalizeDegrees(holdHeading - yawDeg());
                turnCmd = clamp(-HEADING_KP * err, -HEADING_MAX_TURN, HEADING_MAX_TURN);
            }
            setDrive(fwd, strafe, turnCmd);
        }
        double sec = Math.min(t.seconds(), maxSec);
        stopDrive();
        return sec;
    }

    private void turnToHeading(double targetDeg) {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < 1.5) {
            updateAll();
            double err = AngleUnit.normalizeDegrees(targetDeg - yawDeg());  // + means turn counterclockwise
            if (Math.abs(err) < 2.0) break;
            double turn = clamp(-HEADING_KP * err, -HEADING_MAX_TURN, HEADING_MAX_TURN);
            if (Math.abs(turn) < AIM_MIN_TURN) turn = Math.signum(turn) * AIM_MIN_TURN;
            setDrive(0, 0, turn);
        }
        stopDrive();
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
        currentTurn = turn;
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

    // ---------- drive encoders ----------
    private void resetDriveEncoders() {
        if (!USE_DRIVE_ENCODERS) return;
        for (DcMotorEx m : new DcMotorEx[]{frontLeft, frontRight, backLeft, backRight}) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);  // we still read the encoder in this mode
        }
    }

    /** How far forward the wheels have rolled since start, in inches. */
    private double forwardInches() {
        if (!USE_DRIVE_ENCODERS) return 0;
        double t = frontLeft.getCurrentPosition() + frontRight.getCurrentPosition()
                + backLeft.getCurrentPosition() + backRight.getCurrentPosition();
        return t / 4.0 / DRIVE_TICKS_PER_IN;
    }

    /** How far right the wheels say we strafed since start, in inches (mecanum math). */
    private double strafeInches() {
        if (!USE_DRIVE_ENCODERS) return 0;
        double t = frontLeft.getCurrentPosition() - frontRight.getCurrentPosition()
                - backLeft.getCurrentPosition() + backRight.getCurrentPosition();
        return t / 4.0 / DRIVE_TICKS_PER_IN * STRAFE_SIGN;
    }

    // =====================================================================
    // Mechanisms
    // =====================================================================

    /** Intake + transfer together, like holding right trigger in TeleOp. */
    private void setFeed(double power) {
        intake.setPower(power);
        transfer.setPower(power);
    }

    /** Closed blocks balls. If the flap isn't used for shooting, leave it open like TeleOp. */
    private void closeFlap() {
        flap.setPosition(USE_FLAP_TO_SHOOT ? FLAP_CLOSED : FLAP_OPEN);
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

    private void aimTurret(double errDeg) {
        if (CAMERA_ON_TURRET) {
            // camera moves with the turret, so tx is "how much more to turn"
            setTurretDeg(turretDeg() + TURRET_SIGN * TURRET_AIM_GAIN * errDeg);
        } else {
            // camera is on the chassis, so tx is "where the turret should point"
            setTurretDeg(TURRET_SIGN * errDeg);
        }
    }

    private void keepTurretAimed() {
        if (turret != null && tagVisible) aimTurret(tagTx - TX_OFFSET_DEG);
    }

    // =====================================================================
    // Vision
    // =====================================================================

    /**
     * Finds the closest one of OUR tags in the latest Limelight result, then aims at the middle of
     * its CELL. Each CELL has a sticker with 4 tags (30-33, 34-37, ...), so we average the tx of every
     * tag we can see from that same sticker. Aiming at one corner tag was about 4 degrees off in the sim.
     */
    private void updateVision() {
        boolean seen = false;
        boolean newFrame = false;

        if (limelight != null) {
            LLResult result = limelight.getLatestResult();
            if (result != null && result.isValid() && result.getStaleness() <= MAX_RESULT_AGE_MS) {
                long stamp = result.getControlHubTimeStampNanos();
                newFrame = stamp != lastFrameNanos;
                lastFrameNanos = stamp;

                // 1. closest of our tags
                double bestRank = Double.MAX_VALUE;
                for (LLResultTypes.FiducialResult fr : result.getFiducialResults()) {
                    int id = fr.getFiducialId();
                    if (!isOurTag(id)) continue;
                    double d = distanceMeters(fr);
                    double rank = Double.isNaN(d) ? 1e6 : d;   // unknown distance loses to a known one
                    if (!seen || rank < bestRank) {
                        seen = true;
                        bestRank = rank;
                        tagId = id;
                        tagTx = aimAngleDeg(fr);
                        tagDistM = d;
                    }
                }

                // 2. average every visible tag on that same 4-tag sticker
                if (seen && AIM_AT_CELL_CENTER && tagId >= 30 && tagId <= 45) {
                    int cell = (tagId - 30) / 4;
                    double sum = 0;
                    int count = 0;
                    for (LLResultTypes.FiducialResult fr : result.getFiducialResults()) {
                        int id = fr.getFiducialId();
                        if (id >= 30 && id <= 45 && (id - 30) / 4 == cell) {
                            sum += aimAngleDeg(fr);
                            count++;
                        }
                    }
                    if (count > 0) tagTx = sum / count;
                    tagsInCell = count;
                } else {
                    tagsInCell = seen ? 1 : 0;
                }
            }
        }

        tagVisible = seen;
        if (!seen) {
            tagFrames = 0;
        } else if (newFrame) {
            tagFrames++;   // only count fresh camera frames, not the same frame read twice
        }
    }

    private boolean isOurTag(int id) {
        int[] ids = isRed() ? RED_TAG_IDS : BLUE_TAG_IDS;
        if (ids.length == 0) return true;
        for (int allowed : ids) {
            if (allowed == id) return true;
        }
        return false;
    }

    /**
     * Left/right angle to aim at this tag (positive = right). Normally just tx.
     * With AIM_FROM_3D, it uses the tag's 3D position from the Limelight instead, which fixes the error
     * from the camera tilting up and from the camera not sitting on the turret's spin center.
     * Limelight camera space: x = right, y = down, z = straight out of the lens.
     */
    private double aimAngleDeg(LLResultTypes.FiducialResult fr) {
        if (!AIM_FROM_3D) return fr.getTargetXDegrees();
        try {
            Pose3D pose = fr.getTargetPoseCameraSpace();
            if (pose == null || pose.getPosition() == null) return fr.getTargetXDegrees();
            Position p = pose.getPosition().toUnit(DistanceUnit.INCH);
            if (p.z <= 0) return fr.getTargetXDegrees();
            double pitch = Math.toRadians(CAMERA_PITCH_DEG);
            double forward = p.z * Math.cos(pitch) + p.y * Math.sin(pitch);   // level distance in front of the camera
            double right = p.x;
            return Math.toDegrees(Math.atan2(right + CAMERA_RIGHT_OF_TURRET_IN, forward + CAMERA_FWD_OF_TURRET_IN));
        } catch (Exception e) {
            return fr.getTargetXDegrees();
        }
    }

    /** Straight-line camera-to-tag distance, same as LimelightAprilTagAdjusting. NaN if unknown. */
    private double distanceMeters(LLResultTypes.FiducialResult fr) {
        try {
            Pose3D pose = fr.getTargetPoseCameraSpace();
            if (pose == null || pose.getPosition() == null) return Double.NaN;
            Position p = pose.getPosition().toUnit(DistanceUnit.METER);
            return Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
        } catch (Exception e) {
            return Double.NaN;
        }
    }

    // =====================================================================
    // Loop stuff
    // =====================================================================

    /** Call this every loop: shooter control, camera, telemetry. */
    private void updateAll() {
        long now = System.nanoTime();
        double dt = (now - lastLoopNanos) / 1e9;
        lastLoopNanos = now;

        if (countTurns) turnSeconds += currentTurn * dt;
        updateShooter(dt);
        updateVision();

        telemetry.addData("Phase", phase);
        telemetry.addData("Time", "%.1f s", matchTimer.seconds());
        addTagTelemetry();
        telemetry.addData("Strafed out", USE_DRIVE_ENCODERS
                ? String.format("%.1f s | %.1f in", strafeOutSec, strafeOutIn)
                : String.format("%.1f s", strafeOutSec));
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
            telemetry.addData("Tag", "ID %d (%d on sticker) | tx %.1f deg | %.2f m | frames %d",
                    tagId, tagsInCell, tagTx, tagDistM, tagFrames);
        } else {
            telemetry.addData("Tag", "none");
        }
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
        DcMotorEx[] drive = {frontLeft, frontRight, backLeft, backRight};
        for (DcMotorEx m : drive) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        ramp.setPosition(RAMP_POSITION);
        closeFlap();   // closed at INIT so preloads can't roll into the flywheel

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

        // Limelight: if it's missing, the auto still runs. It just won't shoot.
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
