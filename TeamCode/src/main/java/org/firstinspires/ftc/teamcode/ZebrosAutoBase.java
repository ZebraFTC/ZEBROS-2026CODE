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
 * Zebros 30415 BIOBUZZ auto.
 *
 * We don't have odometry, so every drive move is "this power for this many seconds".
 * The AprilTags on the bottom of our HIVE CELLs tell us if we're somewhere we can shoot from.
 *
 * The plan:
 *   1. Spin up the flywheel and drive forward, then strafe to the side  (START_TO_SHOOT)
 *   2. Scan for one of our alliance's HIVE tags
 *   3. If we see one: aim with the turret (or the drivetrain if there's no turret),
 *      open the flap, and run intake + transfer to shoot the 4 preloads
 *   4. Drive to the pickup spot, intake, drive back the same way, scan + aim + shoot again
 *   5. Park in the LOADING ZONE
 * If we never see a tag we don't shoot. We just park.
 *
 * The flap stays closed (0) the whole time except while shooting (0.3).
 *
 * Every number you'll want to tune is in the TUNING section right below.
 * Paths are written for RED. BLUE flips strafe and turn for you.
 */
public abstract class ZebrosAutoBase extends LinearOpMode {

    /** true for RED, false for BLUE. Set by ZebrosAutoRed / ZebrosAutoBlue. */
    protected abstract boolean isRed();

    // =====================================================================
    // TUNING
    // =====================================================================

    // ---------- Paths ----------
    // Each step is {forward, strafeRight, turnClockwise, seconds}. Powers go from -1 to 1.
    // These are PLACEHOLDERS. Time them on a real field.
    public static double[][] START_TO_SHOOT = {
            {0.40, 0.00, 0.00, 0.90},   // forward off the wall
            {0.00, 0.50, 0.00, 0.80},   // strafe to the side
    };
    // From the shooting spot to where the pollen is.
    public static double[][] SHOOT_TO_PICKUP = {
            {0.00, 0.50, 0.00, 0.80},
            {0.40, 0.00, 0.00, 0.50},
    };
    // Slow drive with the intake on to grab pollen.
    public static double[][] PICKUP_CREEP = {
            {0.20, 0.00, 0.00, 1.20},
    };
    // To get back we drive PICKUP_CREEP and then SHOOT_TO_PICKUP backwards. No extra path needed.

    // From the shooting spot into the LOADING ZONE.
    public static double[][] SHOOT_TO_PARK = {
            {-0.40, 0.00, 0.00, 0.80},
    };
    public static double STEP_PAUSE_SEC = 0.15;   // short stop between steps so the robot settles
    public static double STRAFE_SIGN = 1.0;       // flip to -1 if "strafe right" goes left

    // ---------- What the auto does ----------
    public static boolean DO_SECOND_CYCLE = true;
    public static double SECOND_CYCLE_LATEST_START_SEC = 14.0; // too late for a reload after this? just park
    public static double PARK_BY_SEC = 25.0;                    // stop scanning/aiming/shooting and go park
    public static boolean SHOOT_IF_AIM_TIMES_OUT = true;        // pointed at the tag but couldn't settle in time: shoot anyway?

    // ---------- Limelight / AprilTags ----------
    public static int PIPELINE = 0;
    // BIOBUZZ HIVE tags (on the bottom of each CELL, facing down).
    // Your TeleOp turret code uses 1, 2, 3. If you test with those printed tags, add them here.
    // An empty list {} means "any tag counts".
    public static int[] RED_TAG_IDS = {30, 31, 32, 33, 34, 35, 36, 37};
    public static int[] BLUE_TAG_IDS = {38, 39, 40, 41, 42, 43, 44, 45};
    public static boolean AIM_AT_CELL_CENTER = true; // average the 4 tags on a CELL's sticker instead of aiming at one corner
    public static int FRAMES_TO_CONFIRM = 3;        // need the tag in this many new camera frames in a row
    public static long MAX_RESULT_AGE_MS = 250;     // ignore old Limelight results
    public static double SCAN_STILL_SEC = 1.0;      // first look while sitting still
    public static boolean SWEEP_IF_NOT_SEEN = true; // then turn a little each way to look
    public static double SWEEP_SEC = 0.8;           // time per sweep direction
    public static double SWEEP_TURN_POWER = 0.20;
    public static double SWEEP_TURRET_DEG = 50;     // only used if the camera rides on the turret

    // ---------- Aiming ----------
    public static double TX_OFFSET_DEG = 0.0;       // if shots go left/right when "centered", change this
    public static double AIM_TOLERANCE_DEG = 1.5;
    public static int AIM_FRAMES_REQUIRED = 3;      // on target this many loops in a row = aimed
    public static double AIM_TIMEOUT_SEC = 1.5;
    // Drivetrain aiming (only used when there's no turret)
    public static double AIM_TURN_KP = 0.02;        // same as the TeleOp auto-align
    public static double AIM_MAX_TURN = 0.35;
    public static double AIM_MIN_TURN = 0.07;       // smallest power that actually turns the robot
    public static boolean UNDO_AIM_TURN = true;     // turn back after shooting so the next timed path still lines up
    public static double UNDO_TURN_POWER = 0.25;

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
    public static double FEED_TIME_SEC = 2.5;       // total feeding time for 4 pollen
    public static double SHOOT_MAX_SEC = 4.5;       // never spend longer than this on one volley
    public static double FEED_POWER = 1.0;          // intake + transfer while shooting (right trigger in TeleOp)
    // Spin the flywheel while driving to the shooting spot, so it's ready when we get there.
    public static boolean SPIN_UP_WHILE_DRIVING = true;
    // Flap: 0 blocks pollen, 0.3 lets it into the flywheel.
    // Auto keeps it closed while driving and intaking, and only opens it to shoot.
    public static boolean USE_FLAP_TO_SHOOT = true;
    public static double FLAP_CLOSED = 0.0;         // blocks pollen (gamepad2 A in TeleOp)
    public static double FLAP_OPEN = 0.3;           // lets pollen through (TeleOp default)
    public static double FLAP_OPEN_WAIT_SEC = 0.2;  // give the servo time to open before feeding
    public static double RAMP_POSITION = 0.8;       // same as TeleOp init
    // ADRC numbers copied from EncoderDriveTrain
    public static double ADRC_B0 = 4000.0;
    public static double ADRC_OMEGA_O = 40.0;
    public static double ADRC_OMEGA_C = 10.0;

    // ---------- Intake ----------
    public static double INTAKE_POWER = 1.0;
    public static boolean TRANSFER_WHILE_INTAKING = true; // pollen stacks up behind the closed flap
    public static double INTAKE_SETTLE_SEC = 0.4;   // sit still with the intake on after the creep
    public static boolean INTAKE_ON_RETURN = true;  // keep the intake (not the transfer) on while driving back

    // ---------- IMU (optional) ----------
    // Turn this on to keep the robot straight during timed moves and to turn back exactly after aiming.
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
    private boolean countTurns = false;  // true while sweeping/aiming with the drivetrain
    private double turnSeconds = 0;      // (turn power x seconds) from sweeping/aiming, so we can undo it
    private double holdHeading = 0;      // IMU heading to hold during moves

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
            telemetry.addData("Limelight", limelight != null ? "ok" : "MISSING (will just park)");
            telemetry.addData("Aim with", turret != null ? "turret" : "drivetrain");
            telemetry.addData("IMU", imu != null ? "on" : "off");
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

        // 1. Spin up while we drive out
        shooterOn = SPIN_UP_WHILE_DRIVING;
        phase = "drive to shoot spot";
        runPath(START_TO_SHOOT, false);

        // 2 + 3. Look for the goal and shoot the preloads
        boolean shotPreloads = scanAimShoot("preloads");

        // 4. Load up and shoot again (only if the first part worked and there's time)
        if (shotPreloads && DO_SECOND_CYCLE && matchTimer.seconds() < SECOND_CYCLE_LATEST_START_SEC) {
            reload();
            scanAimShoot("cycle 2");
        }

        // 5. Park
        park();
        stopEverything();
    }

    // =====================================================================
    // Big steps
    // =====================================================================

    /** Look for our tag. If we see it, aim and shoot. Returns true if we shot. */
    private boolean scanAimShoot(String what) {
        if (timeToPark()) return false;

        phase = "scan (" + what + ")";
        boolean seen = scanForTag();
        if (!seen) {
            restoreHeading();
            return false;   // no tag = no shooting
        }

        phase = "aim (" + what + ")";
        boolean aimed = aim();

        boolean shot = false;
        // If aiming timed out, only shoot if we got to point at the tag at least once.
        // Otherwise the turret could still be facing straight ahead.
        if (aimed || (SHOOT_IF_AIM_TIMES_OUT && aimHadTarget)) {
            phase = "shoot (" + what + ")";
            shot = shoot();
        }
        restoreHeading();
        return shot;
    }

    /** Drive to the pollen, intake, then drive back to the shooting spot the same way. */
    private void reload() {
        phase = "go to pickup";
        shooterOn = false;
        setFeed(0);
        closeFlap();
        setTurretDeg(0);
        runPath(SHOOT_TO_PICKUP, false);

        phase = "intake";
        setIntake(true, TRANSFER_WHILE_INTAKING);
        runPath(PICKUP_CREEP, false);
        pause(INTAKE_SETTLE_SEC);

        phase = "back to shoot spot";
        shooterOn = SPIN_UP_WHILE_DRIVING;   // spin up on the way back
        setIntake(INTAKE_ON_RETURN, false);
        runPath(PICKUP_CREEP, true);
        runPath(SHOOT_TO_PICKUP, true);
        setIntake(false, false);
    }

    private void park() {
        phase = "park";
        shooterOn = false;
        setFeed(0);
        closeFlap();
        setTurretDeg(0);
        runPath(SHOOT_TO_PARK, false);
        phase = "done";
    }

    // =====================================================================
    // Scan / aim / shoot
    // =====================================================================

    /** Sit still and look. If nothing shows up, sweep a little each way. */
    private boolean scanForTag() {
        if (limelight == null) return false;
        stopDrive();

        if (lookFor(SCAN_STILL_SEC, 0)) return true;
        if (!SWEEP_IF_NOT_SEEN) return false;

        if (turret != null && CAMERA_ON_TURRET) {
            // Swing the turret (and the camera on it) one way, then the other, then back to center.
            setTurretDeg(SWEEP_TURRET_DEG);
            if (lookFor(SWEEP_SEC * 1.5, 0)) return true;
            setTurretDeg(-SWEEP_TURRET_DEG);
            if (lookFor(SWEEP_SEC * 2.0, 0)) return true;
            setTurretDeg(0);
            return lookFor(SWEEP_SEC, 0);
        }

        // Camera is on the chassis: turn right, then left past center, then back to about the start.
        countTurns = true;
        boolean found = lookFor(SWEEP_SEC, SWEEP_TURN_POWER)
                || lookFor(SWEEP_SEC * 2.0, -SWEEP_TURN_POWER)
                || lookFor(SWEEP_SEC, SWEEP_TURN_POWER);
        countTurns = false;
        return found;
    }

    /** Sit (or turn at turnPower) for up to sec seconds. True as soon as the tag is confirmed. */
    private boolean lookFor(double sec, double turnPower) {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < sec && !timeToPark()) {
            updateAll();
            if (tagFrames >= FRAMES_TO_CONFIRM) {
                stopDrive();
                return true;
            }
            setDrive(0, 0, turnPower);
        }
        stopDrive();
        return false;
    }

    /** Point at the tag. Uses the turret if we have one, otherwise turns the robot. */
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
     * Wait for the flywheel, open the flap, then run intake + transfer until all 4 should be gone.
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
     * After drivetrain aiming/sweeping, turn back to the heading we had before,
     * so the next timed path still points the right way.
     */
    private void restoreHeading() {
        countTurns = false;
        if (imu != null) {
            turnToHeading(holdHeading);
            turnSeconds = 0;
            return;
        }
        if (!UNDO_AIM_TURN || Math.abs(turnSeconds) < 0.02) {
            turnSeconds = 0;
            return;
        }
        // Rough undo: same amount of turning, the other way.
        double sec = Math.abs(turnSeconds) / UNDO_TURN_POWER;
        double power = -Math.signum(turnSeconds) * UNDO_TURN_POWER;
        turnSeconds = 0;
        timedDrive(0, 0, power, sec);
        pause(STEP_PAUSE_SEC);
    }

    // =====================================================================
    // Driving
    // =====================================================================

    /** Run a list of {forward, strafe, turn, seconds} steps. backwards = run it in reverse to retrace it. */
    private void runPath(double[][] steps, boolean backwards) {
        double mirror = isRed() ? 1 : -1;
        double dir = backwards ? -1 : 1;
        int n = steps.length;
        for (int i = 0; i < n && opModeIsActive(); i++) {
            double[] s = backwards ? steps[n - 1 - i] : steps[i];
            timedDrive(dir * s[0], dir * s[1] * mirror, dir * s[2] * mirror, s[3]);
            pause(STEP_PAUSE_SEC);
        }
    }

    /** Drive at these powers for sec seconds. With the IMU on, it also holds heading on non-turning moves. */
    private void timedDrive(double fwd, double strafe, double turn, double sec) {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < sec) {
            updateAll();
            double turnCmd = turn;
            if (imu != null && turn == 0) {
                double err = AngleUnit.normalizeDegrees(holdHeading - yawDeg());
                turnCmd = clamp(-HEADING_KP * err, -HEADING_MAX_TURN, HEADING_MAX_TURN);
            }
            setDrive(fwd, strafe, turnCmd);
        }
        stopDrive();
        if (imu != null && turn != 0) holdHeading = yawDeg();  // a planned turn sets the new heading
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

    // =====================================================================
    // Mechanisms
    // =====================================================================

    private void setIntake(boolean on, boolean withTransfer) {
        intake.setPower(on ? INTAKE_POWER : 0);
        transfer.setPower(on && withTransfer ? INTAKE_POWER : 0);
    }

    /** Intake + transfer together, like holding right trigger in TeleOp. */
    private void setFeed(double power) {
        intake.setPower(power);
        transfer.setPower(power);
    }

    /** Closed blocks pollen. If the flap isn't used for shooting, leave it open like TeleOp. */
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
                        tagTx = fr.getTargetXDegrees();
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
                            sum += fr.getTargetXDegrees();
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

        // Limelight: if it's missing, the auto still runs and just parks.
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
