package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Mechanisms.HiveTagCamera;
import org.firstinspires.ftc.teamcode.Mechanisms.ShooterFeeder;
import org.firstinspires.ftc.teamcode.odometry.DriveToPose;
import org.firstinspires.ftc.teamcode.odometry.FieldConstants;
import org.firstinspires.ftc.teamcode.odometry.FusedLocalizer;
import org.firstinspires.ftc.teamcode.odometry.LimelightPose;
import org.firstinspires.ftc.teamcode.odometry.Localizer;
import org.firstinspires.ftc.teamcode.odometry.MecanumEncoderLocalizer;
import org.firstinspires.ftc.teamcode.odometry.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.odometry.Pose2d;
import org.firstinspires.ftc.teamcode.odometry.PoseAimer;

/**
 * SKELETON odometry auto ("Zebros Odo Auto (skeleton) RED/BLUE"). Separate from the V4 auto on purpose.
 *
 * Everything is in field coordinates: we know where we start (FieldConstants.START), the localizer keeps track
 * of where we are, DriveToPose drives to the shooting spot, and PoseAimer points the robot (or the turret) at
 * the goal from our position. No camera needed to aim, so it still works when the tag is blocked.
 *
 * What's real now: drive-wheel + IMU odometry (MecanumEncoderLocalizer), go-to-pose, pose aiming, shooting.
 * What's a skeleton: Pinpoint pods (PinpointLocalizer), Limelight MegaTag2 corrections (LimelightPose, off),
 * the RPM-vs-distance table, and EVERY field number in FieldConstants (placeholders that match the sim).
 *
 * To make it real: calibrate MecanumEncoderLocalizer with "Zebros Odometry Test", measure the field spots,
 * fill in PoseAimer.RPM_TABLE, then test on the field.
 */
public abstract class ZebrosOdoAutoBase extends LinearOpMode {

    protected abstract boolean isRed();

    // ---------- Settings ----------
    public static boolean USE_PINPOINT = true;      // use a "pinpoint" from the config if there is one
    public static boolean USE_IMU = true;
    public static RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO = RevHubOrientationOnRobot.LogoFacingDirection.UP;
    public static RevHubOrientationOnRobot.UsbFacingDirection HUB_USB = RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;
    public static boolean AIM_WITH_TURRET = false;  // false = turn the robot to face the goal (turret straight)
    public static double TURRET_TICKS_PER_DEG = (384.5 * (75.0 / 25.0)) / 360.0;
    public static double TURRET_SIGN = 1.0;
    public static double TURRET_POWER = 0.35;
    public static double AIM_TOL_DEG = 1.5;
    public static double DRIVE_TIMEOUT_SEC = 4.0;
    public static double AIM_TIMEOUT_SEC = 1.5;
    public static int SHOTS = 4;
    public static double SHOOT_MAX_SEC = 7.0;
    public static boolean PARK_ENABLED = true;
    // Camera trim at the end of aiming: if our HIVE tag is in view, center it (pose aim gets us close first).
    public static boolean CAMERA_FINE_AIM = true;
    public static double CAMERA_LOOK_SEC = 0.6;
    public static int CAMERA_CONFIRM_FRAMES = 3;
    public static double TX_OFFSET_DEG = 0.0;
    // Once the camera confirms we're pointed at the goal, set the odometry heading to "facing the goal".
    // OFF by default: ChatGPT's point (Dec 15 review) is that the tags ride on CELLs that move when the HIVE tips,
    // so a centered tag doesn't prove which way we face. The camera trim still fixes the AIM either way.
    public static boolean TAG_HEADING_RESET = false;
    public static double FLAP_SHOOT = 0.0, FLAP_HOLD = 0.3;   // TeleOp: 0 = open, 0.3 = closed
    public static double ADRC_B0 = 4000.0, ADRC_OMEGA_O = 40.0, ADRC_OMEGA_C = 10.0;

    // ---------- Hardware ----------
    private DcMotorEx fl, fr, bl, br, turret;
    private ShooterFeeder shooter;
    private HiveTagCamera cam;
    private boolean cameraAimed = false;
    private Localizer loc;
    private final DriveToPose driver = new DriveToPose();
    private String phase = "init", result = "-";
    private long startNanos;

    @Override
    public void runOpMode() {
        initHardware();
        loc.setPose(FieldConstants.start(isRed()));

        while (opModeInInit()) {
            loc.update();
            telemetry.addData("Auto", "ODOMETRY SKELETON %s (field numbers are placeholders)", isRed() ? "RED" : "BLUE");
            telemetry.addData("Pose", loc.getPose());
            telemetry.addData("Localizer", loc.status());
            telemetry.addData("Aim from here", PoseAimer.solve(loc.getPose(), null, goalX(), goalY()));
            telemetry.update();
        }
        if (isStopRequested()) { shooter.allOff(); return; }
        startNanos = System.nanoTime();
        loc.setPose(FieldConstants.start(isRed()));

        // 1. Drive to the shooting spot, already facing the goal. Spin up on the way.
        Pose2d spot = FieldConstants.shoot(isRed());
        PoseAimer.Solution atSpot = PoseAimer.solve(spot, null, goalX(), goalY());
        shooter.rpm = atSpot.rpm;
        shooter.setOn(true);
        Pose2d target = AIM_WITH_TURRET ? spot : spot.withHeading(atSpot.robotHeadingRad);
        phase = "drive to shoot spot";
        boolean there = driveTo(target, DRIVE_TIMEOUT_SEC);

        // 2. Aim from wherever we actually ended up.
        phase = "aim (pose)";
        boolean aimed = !poseDead && aim(AIM_TIMEOUT_SEC);
        if (CAMERA_FINE_AIM && cam.present() && !AIM_WITH_TURRET) {
            phase = "aim (camera trim)";
            cameraAimed = cameraTrim();
        }
        result = (poseDead ? "ODOMETRY NOT MOVING (encoders?)" : there ? "reached spot" : "drive timed out") + ", "
                + (aimed ? "pose-aimed" : "pose aim not confirmed")
                + (cameraAimed ? ", camera-trimmed" : "");

        // 3. Shoot. Keep holding the aim between balls.
        phase = "shoot (preloads)";
        shooter.rpm = PoseAimer.solve(loc.getPose(), null, goalX(), goalY()).rpm;
        shooter.startShots(SHOTS, SHOOT_MAX_SEC);
        while (opModeIsActive()) {
            boolean ok = cameraAimed || poseDead || holdAim();
            if (cameraAimed) stopDrive();
            update(ok);
            ShooterFeeder.State s = shooter.state();
            if (s == ShooterFeeder.State.DONE || s == ShooterFeeder.State.OFF) break;
        }
        result += " | " + shooter.shotsSeen() + " shots (" + shooter.why() + ")";
        shooter.allOff();
        setTurretDeg(0);

        // 4. Park.
        if (PARK_ENABLED && !poseDead) {
            phase = "park";
            driveTo(FieldConstants.park(isRed()), DRIVE_TIMEOUT_SEC);
        }
        phase = "done";
        stopDrive();
        update(true);
        shooter.allOff();
    }

    private double goalX() { return FieldConstants.goalX(isRed()); }
    private double goalY() { return FieldConstants.goalY(isRed()); }

    private boolean poseDead = false;

    private boolean driveTo(Pose2d target, double timeoutSec) {
        driver.reset();
        long start = System.nanoTime();
        Pose2d first = loc.getPose();
        while (opModeIsActive() && (System.nanoTime() - start) / 1e9 < timeoutSec) {
            update(true);
            Pose2d p = loc.getPose();
            if (driver.atTarget(p, target)) { stopDrive(); return true; }
            // Half a second of driving and the odometry hasn't moved at all: encoders aren't counting. Stop NOW,
            // or we'd drive blind across the field.
            if ((System.nanoTime() - start) / 1e9 > 0.5 && p.distanceTo(first) < 0.3
                    && Math.abs(Math.toDegrees(Pose2d.wrap(p.heading - first.heading))) < 1 && first.distanceTo(target) > 2) {
                poseDead = true;
                break;
            }
            double[] pw = driver.powers(p, target);
            setDrive(pw[0], pw[1], pw[2]);
            if (AIM_WITH_TURRET) aimTurret();
        }
        stopDrive();
        return false;
    }

    /** Point at the goal from where we are. Returns true once on target. */
    private boolean aim(double timeoutSec) {
        long start = System.nanoTime();
        int good = 0;
        while (opModeIsActive() && (System.nanoTime() - start) / 1e9 < timeoutSec) {
            update(true);
            if (holdAim()) good++; else good = 0;
            if (good >= 5) return true;
        }
        return false;
    }

    /**
     * Center our tag with small turns. Returns true once it stays centered for CAMERA_CONFIRM_FRAMES frames.
     * If TAG_HEADING_RESET, also tells the odometry "we're facing the goal now".
     */
    private boolean cameraTrim() {
        long start = System.nanoTime();
        int good = 0;
        boolean everSeen = false;
        double limit = CAMERA_LOOK_SEC + AIM_TIMEOUT_SEC;
        while (opModeIsActive() && (System.nanoTime() - start) / 1e9 < limit) {
            update(true);
            if (!cam.visible()) {
                stopDrive();
                good = 0;
                if ((System.nanoTime() - start) / 1e9 > CAMERA_LOOK_SEC && !everSeen) break;   // never saw it
                continue;
            }
            everSeen = true;
            double err = cam.tx() - TX_OFFSET_DEG;   // + = tag is to the right
            if (Math.abs(err) <= AIM_TOL_DEG) {
                stopDrive();
                if (cam.newFrame()) good++;
                if (good >= CAMERA_CONFIRM_FRAMES) {
                    if (TAG_HEADING_RESET) {
                        Pose2d p = loc.getPose();
                        PoseAimer.Solution sol = PoseAimer.solve(p, null, goalX(), goalY());
                        loc.setPose(p.withHeading(sol.robotHeadingRad + Math.toRadians(-err)));
                    }
                    return true;
                }
            } else {
                good = 0;
                double turn = Math.max(-0.3, Math.min(0.3, 0.02 * err));   // tag right = turn clockwise
                if (Math.abs(turn) < 0.1) turn = Math.signum(turn) * 0.1;
                setDrive(0, 0, turn);
            }
        }
        stopDrive();
        return false;
    }

    /** One step of aiming. Returns true if on target now. */
    private boolean holdAim() {
        PoseAimer.Solution sol = PoseAimer.solve(loc.getPose(), null, goalX(), goalY());
        if (AIM_WITH_TURRET && turret != null && sol.turretCanReach) {
            stopDrive();
            aimTurret();
            return Math.abs(turretDeg() - sol.turretDeg) <= AIM_TOL_DEG;
        }
        double err = Math.toDegrees(Pose2d.wrap(sol.robotHeadingRad - loc.getPose().heading));   // + = turn CCW
        if (Math.abs(err) <= AIM_TOL_DEG || shooter.busyFeeding()) { stopDrive(); return Math.abs(err) <= AIM_TOL_DEG; }
        double turn = Math.max(-0.3, Math.min(0.3, -0.02 * err));
        if (Math.abs(turn) < 0.1) turn = Math.signum(turn) * 0.1;
        setDrive(0, 0, turn);
        return false;
    }

    private void aimTurret() {
        PoseAimer.Solution sol = PoseAimer.solve(loc.getPose(), loc.getVelocity(), goalX(), goalY());
        setTurretDeg(sol.turretDeg);
    }

    private void update(boolean aimOk) {
        loc.update();
        cam.update();
        shooter.update(aimOk);
        Pose2d p = loc.getPose();
        telemetry.addData("Phase", phase);
        telemetry.addData("Result", result);
        telemetry.addData("Time", "%.1f s", (System.nanoTime() - startNanos) / 1e9);
        telemetry.addData("Pose", p);
        telemetry.addData("Localizer", loc.status());
        telemetry.addData("Aim", PoseAimer.solve(p, null, goalX(), goalY()));
        telemetry.addData("Camera", cam);
        telemetry.addData("Shooter", "%s | %.0f / %.0f | shots %d", shooter.state(), shooter.velocity(),
                shooter.targetTicksPerSec(), shooter.shotsSeen());
        telemetry.update();
    }

    private void setDrive(double fwd, double strafe, double turn) {
        double a = fwd + turn + strafe, b = fwd - turn - strafe, c = fwd + turn - strafe, d = fwd - turn + strafe;
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(a), Math.abs(b)), Math.max(Math.abs(c), Math.abs(d))));
        fl.setPower(a / max);
        fr.setPower(b / max);
        bl.setPower(c / max);
        br.setPower(d / max);
    }

    private void stopDrive() { setDrive(0, 0, 0); }

    private void setTurretDeg(double deg) {
        if (turret == null) return;
        turret.setTargetPosition((int) Math.round(TURRET_SIGN * deg * TURRET_TICKS_PER_DEG));
        turret.setPower(TURRET_POWER);
    }

    private double turretDeg() {
        return turret == null ? 0 : TURRET_SIGN * turret.getCurrentPosition() / TURRET_TICKS_PER_DEG;
    }

    private void initHardware() {
        fl = hardwareMap.get(DcMotorEx.class, "FL");
        fr = hardwareMap.get(DcMotorEx.class, "FR");
        bl = hardwareMap.get(DcMotorEx.class, "BL");
        br = hardwareMap.get(DcMotorEx.class, "BR");
        for (DcMotorEx m : new DcMotorEx[]{fl, fr, bl, br}) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        fl.setDirection(DcMotorSimple.Direction.REVERSE);
        bl.setDirection(DcMotorSimple.Direction.REVERSE);
        Servo ramp = hardwareMap.tryGet(Servo.class, "Ramp");
        if (ramp != null) ramp.setPosition(0.8);

        shooter = new ShooterFeeder(hardwareMap, ADRC_B0, ADRC_OMEGA_O, ADRC_OMEGA_C);
        shooter.flapShoot = FLAP_SHOOT;
        shooter.flapHold = FLAP_HOLD;
        shooter.holdBalls();

        turret = hardwareMap.tryGet(DcMotorEx.class, "Turret");
        if (turret != null) {
            turret.setDirection(DcMotorSimple.Direction.FORWARD);
            turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            turret.setTargetPosition(0);
            turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            turret.setPower(0.3);
        }

        // Localizer: Pinpoint pods if we have them, else drive wheels (+ IMU).
        Localizer base = null;
        GoBildaPinpointDriver pp = USE_PINPOINT ? hardwareMap.tryGet(GoBildaPinpointDriver.class, "pinpoint") : null;
        if (pp != null) base = new PinpointLocalizer(pp);
        if (base == null) {
            IMU imu = USE_IMU ? hardwareMap.tryGet(IMU.class, "imu") : null;
            if (imu != null) {
                imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(HUB_LOGO, HUB_USB)));
                imu.resetYaw();
            }
            base = new MecanumEncoderLocalizer(fl, fr, bl, br, imu);
        }
        Limelight3A ll = hardwareMap.tryGet(Limelight3A.class, "limelight");
        if (ll != null) {
            ll.setPollRateHz(100);
            ll.pipelineSwitch(0);
            ll.start();
        }
        loc = new FusedLocalizer(base, new LimelightPose(ll));
        cam = new HiveTagCamera(ll, isRed());
    }
}
