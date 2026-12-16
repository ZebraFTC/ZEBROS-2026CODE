package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Mechanisms.ADRC_driver;
import org.firstinspires.ftc.teamcode.odometry.DriveToPose;
import org.firstinspires.ftc.teamcode.odometry.Localizer;
import org.firstinspires.ftc.teamcode.odometry.MecanumEncoderLocalizer;
import org.firstinspires.ftc.teamcode.odometry.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.odometry.Pose2d;

/**
 * "Zebros Odometry Drive Test": our EncoderDriveTrain TeleOp, plus odometry (goBILDA Pinpoint on I2C port 1)
 * used to keep the robot steady. EncoderDriveTrain itself is NOT changed. Every control from it works the same.
 *
 * What the odometry adds:
 *   HEADING HOLD (on at start, gamepad1 Y toggles): when you let go of the turn stick, the robot keeps pointing
 *     the way it was. Bumps and strafe twist get corrected. If it ever fights you, it turns itself off.
 *   FIELD-CENTRIC (gamepad1 BACK toggles, off at start): push the stick away from you = robot goes away from you,
 *     whichever way it's facing. Gamepad1 RIGHT STICK BUTTON = "the way the robot faces now is forward".
 *   POSITION HOLD (gamepad1 X toggles, off at start): when all sticks are let go, the robot holds its spot and
 *     pushes back if something bumps it. Touch a stick and you're driving again.
 *   TURRET HOLD (gamepad2 BACK toggles, off at start): the turret keeps pointing the same way on the FIELD while
 *     the robot turns under it (within +/-60 deg). Off = turret locked at 0, same as EncoderDriveTrain.
 *
 * Config: Pinpoint on I2C Bus 1, named "pinpoint". If it's missing, it uses the drive wheel encoders instead
 * (the screen says which).
 *
 * First test (robot on the floor, nothing near it):
 *   1. Push the robot forward by hand: "X pod" should count up. Push it left: "Y pod" should count up.
 *      If not, flip PinpointLocalizer.X_DIR / Y_DIR.
 *   2. Spin it in place 3 turns: "From start" right/forward should stay within about 1 in. If they drift in a
 *      circle, flip the sign of one pod offset in PinpointLocalizer (both are 6 in now: x right, y forward).
 *   3. Strafe left and right with heading hold on. The robot should stay pointed straight.
 */
@TeleOp(name = "Zebros Odometry Drive Test", group = "Zebros Test")
public class ZebrosOdometryDriveTest extends LinearOpMode {

    // ---------- Heading hold ----------
    public static double HOLD_KP = 0.025;          // turn power per degree off
    public static double HOLD_KD = 0.0015;         // turn power per degree/second (damps it)
    public static double HOLD_MAX = 0.4;
    public static double HOLD_MIN = 0.07;          // smallest correction that actually turns the robot
    public static double HOLD_TOL_DEG = 0.75;      // closer than this = good enough, no correction
    public static double HOLD_GIVE_UP_DEG = 45;    // if it's this far off, something is wrong: turn hold off
    public static double TURN_SETTLE_DPS = 10;     // after you let go of turn, wait until it's this slow, then lock
                                                   // (sim: 40 snapped back ~3 deg after a fast turn, 10 only 0.4)
    public static double STICK_DEADBAND = 0.05;

    // ---------- Position hold ----------
    public static double POS_HOLD_DELAY_SEC = 0.3; // sticks let go this long before we lock the spot

    // ---------- Turret hold ----------
    public static double TURRET_TICKS_PER_DEG = (384.5 * (75.0 / 25.0)) / 360.0;
    public static double TURRET_LIMIT_DEG = 60.0;
    public static double TURRET_SIGN = 1.0;        // set to -1 if the turret turns the WRONG way to stay on target
    public static double TURRET_HOLD_POWER = 0.5;

    public double MovePower;
    boolean shoot;
    public double targetShootRPM;

    public DcMotorEx FrontLeft, FrontRight, BackLeft, BackRight;
    public DcMotorEx turret;
    public Servo flap, ramp;
    public DcMotor intake, transfer;
    public DcMotorEx shooter;

    private Localizer odo;
    private PinpointLocalizer pinpoint;   // null if we fell back to wheel encoders
    private final DriveToPose holder = new DriveToPose();

    @Override
    public void runOpMode() {
        shoot = false;
        MovePower = .95;
        targetShootRPM = 1000.0;

        // ===== same hardware setup as EncoderDriveTrain =====
        intake = hardwareMap.get(DcMotor.class, "Intake");
        transfer = hardwareMap.get(DcMotor.class, "Transfer");
        shooter = hardwareMap.get(DcMotorEx.class, "Shooter");
        turret = hardwareMap.get(DcMotorEx.class, "Turret");
        ramp = hardwareMap.get(Servo.class, "Ramp");
        flap = hardwareMap.get(Servo.class, "Flap");

        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);

        turret.setDirection(DcMotorSimple.Direction.FORWARD);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setTargetPosition(0);
        turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turret.setPower(0.3);

        FrontLeft = hardwareMap.get(DcMotorEx.class, "FL");
        FrontRight = hardwareMap.get(DcMotorEx.class, "FR");
        BackLeft = hardwareMap.get(DcMotorEx.class, "BL");
        BackRight = hardwareMap.get(DcMotorEx.class, "BR");
        for (DcMotorEx m : new DcMotorEx[]{FrontLeft, FrontRight, BackLeft, BackRight}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        FrontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        BackLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        ramp.setPosition(.8);

        ADRC_driver shooter_adrc = new ADRC_driver(4000.0, 40.0, 10.0);

        // ===== odometry =====
        GoBildaPinpointDriver pp = null;
        for (String name : new String[]{"pinpoint", "Pinpoint", "odo", "odometry"}) {
            pp = hardwareMap.tryGet(GoBildaPinpointDriver.class, name);
            if (pp != null) break;
        }
        if (pp != null) {
            pinpoint = new PinpointLocalizer(pp);
            odo = pinpoint;
        } else {
            odo = new MecanumEncoderLocalizer(FrontLeft, FrontRight, BackLeft, BackRight, null);
        }
        odo.setPose(new Pose2d(0, 0, 0));

        while (opModeInInit()) {
            odo.update();
            telemetry.addData("Odometry", pinpoint != null ? "Pinpoint (" + odo.status() + ")"
                    : "NO PINPOINT FOUND: using drive wheel encoders (name it \"pinpoint\" on I2C Bus 1)");
            telemetry.addData("Pose", odo.getPose());
            if (pinpoint != null) telemetry.addData("Pods", pinpoint.rawPods());
            telemetry.addLine("Keep the robot still for a second after INIT (Pinpoint is calibrating)");
            telemetry.update();
        }
        if (isStopRequested()) return;

        long lastTimeNanos = System.nanoTime();
        shooter_adrc.reset(shooter.getVelocity());

        boolean headingHold = true, fieldCentric = false, positionHold = false, turretHold = false;
        boolean lastY = false, lastBack1 = false, lastX1 = false, lastRsb = false, lastBack2 = false, lastX2 = false;
        double holdHeading = odo.getPose().heading;   // radians
        boolean headingLocked = true;
        double forwardHeading = odo.getPose().heading; // field-centric "forward"
        Pose2d holdPose = null;
        Pose2d startPose = odo.getPose();               // for the "From start" readout
        long idleSince = System.nanoTime();
        double turretFieldDeg = 0;                     // turret hold: direction on the field we keep pointing
        long xReverseEndNanos = 0;
        String warning = "";

        while (opModeIsActive()) {
            long now = System.nanoTime();
            double dt = (now - lastTimeNanos) / 1e9;
            lastTimeNanos = now;

            odo.update();
            Pose2d pose = odo.getPose();
            double headingDeg = pose.headingDeg();
            double turnRateDps = Math.toDegrees(odo.getVelocity().heading);

            // ---------- toggles ----------
            if (gamepad1.y && !lastY) {
                headingHold = !headingHold;
                holdHeading = pose.heading;
                warning = "";
            }
            if (gamepad1.back && !lastBack1) fieldCentric = !fieldCentric;
            if (gamepad1.x && !lastX1) { positionHold = !positionHold; holdPose = null; }
            if (gamepad1.right_stick_button && !lastRsb) {
                forwardHeading = pose.heading;   // field-centric "forward" = this way
                holdHeading = pose.heading;
                startPose = pose;                // and zero the "From start" readout
            }
            if (gamepad2.back && !lastBack2) {
                turretHold = !turretHold;
                // keep pointing wherever the turret points right now
                turretFieldDeg = headingDeg - TURRET_SIGN * turret.getCurrentPosition() / TURRET_TICKS_PER_DEG;
            }
            lastY = gamepad1.y; lastBack1 = gamepad1.back; lastX1 = gamepad1.x;
            lastRsb = gamepad1.right_stick_button; lastBack2 = gamepad2.back;

            // ---------- turret ----------
            if (turretHold) {
                double want = Pose2d.wrap(Math.toRadians(headingDeg - turretFieldDeg));   // + = turret right
                double deg = Math.max(-TURRET_LIMIT_DEG, Math.min(TURRET_LIMIT_DEG, Math.toDegrees(want)));
                turret.setTargetPosition((int) Math.round(TURRET_SIGN * deg * TURRET_TICKS_PER_DEG));
                turret.setPower(TURRET_HOLD_POWER);
            } else {
                turret.setTargetPosition(0);   // same as EncoderDriveTrain: locked at 0
                turret.setPower(0.3);
            }

            // ---------- drivetrain (same sticks and multipliers as EncoderDriveTrain) ----------
            double drive = -0.8 * gamepad1.left_stick_y;
            double strafe = 1.7 * gamepad1.left_stick_x;
            double turn = 0.8 * gamepad1.right_stick_x;
            boolean turning = Math.abs(gamepad1.right_stick_x) > STICK_DEADBAND;
            boolean moving = Math.abs(gamepad1.left_stick_x) > STICK_DEADBAND || Math.abs(gamepad1.left_stick_y) > STICK_DEADBAND;

            if (fieldCentric) {
                // rotate the stick by how far we've turned from "forward" (heading is counterclockwise +)
                // Example: robot turned 90 deg left, you push "forward" -> it has to strafe RIGHT.
                double a = pose.heading - forwardHeading;
                double d = drive * Math.cos(a) - strafe * Math.sin(a);
                double s = drive * Math.sin(a) + strafe * Math.cos(a);
                drive = d;
                strafe = s;
            }

            boolean holdingSpot = false;
            if (turning || moving) idleSince = now;
            if (positionHold && !turning && !moving && (now - idleSince) / 1e9 >= POS_HOLD_DELAY_SEC) {
                if (holdPose == null) { holdPose = pose; holder.reset(); }
                double[] p = holder.powers(pose, holdPose);      // {forward, strafeRight, turnClockwise}
                // scale back up: the drive mix below multiplies by MovePower
                drive = p[0] / MovePower;
                strafe = p[1] / MovePower;
                turn = p[2] / MovePower;
                holdingSpot = true;
            } else {
                holdPose = null;
            }

            if (!holdingSpot) {
                if (turning) {
                    headingLocked = false;                       // driver is turning
                } else if (!headingLocked && Math.abs(turnRateDps) < TURN_SETTLE_DPS) {
                    holdHeading = pose.heading;                  // just stopped turning: lock HERE (no snap back)
                    headingLocked = true;
                }
                if (headingHold && !turning && headingLocked) {
                    double errDeg = Math.toDegrees(Pose2d.wrap(holdHeading - pose.heading));   // + = need CCW
                    if (Math.abs(errDeg) > HOLD_GIVE_UP_DEG) {
                        headingHold = false;
                        warning = "HEADING HOLD TURNED ITSELF OFF (was " + Math.round(errDeg) + " deg off). Press gamepad1 Y to turn it back on.";
                    } else {
                        double fix = 0;
                        if (Math.abs(errDeg) > HOLD_TOL_DEG) {
                            fix = -(HOLD_KP * errDeg) + HOLD_KD * turnRateDps;   // turn power + = clockwise
                            fix = Math.max(-HOLD_MAX, Math.min(HOLD_MAX, fix));
                            if (Math.abs(fix) < HOLD_MIN) fix = -Math.signum(errDeg) * HOLD_MIN;
                        }
                        turn = fix / MovePower;
                    }
                }
            } else {
                holdHeading = pose.heading;
                headingLocked = true;
            }

            double fl = (drive + turn + strafe) * MovePower;
            double fr = (drive - turn - strafe) * MovePower;
            double bl = (drive + turn - strafe) * MovePower;
            double br = (drive - turn + strafe) * MovePower;
            // EncoderDriveTrain lets the motors clip at 1. At full strafe that clips away the heading correction,
            // so here we scale all four down together instead (same direction, correction kept).
            double max = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(fr)), Math.max(Math.abs(bl), Math.abs(br))));
            FrontLeft.setPower(fl / max);
            FrontRight.setPower(fr / max);
            BackLeft.setPower(bl / max);
            BackRight.setPower(br / max);

            // ---------- ADRC shooter (same as EncoderDriveTrain) ----------
            double currentVelocity = shooter.getVelocity();
            double motorPower = 0;
            if (shoot) {
                motorPower = shooter_adrc.calculate((targetShootRPM / 60.0) * 28.0, currentVelocity, dt);
                shooter.setPower(motorPower);
            } else {
                shooter.setPower(0);
                shooter_adrc.reset(currentVelocity);
            }

            // ---------- intake & transfer (same buttons; gamepad2 X reverse no longer freezes the loop) ----------
            if (gamepad2.x && !lastX2) xReverseEndNanos = now + 250_000_000L;
            lastX2 = gamepad2.x;
            if (now < xReverseEndNanos) {
                intake.setPower(-0.5);
                transfer.setPower(-0.5);
            } else if (gamepad2.right_trigger > 0.5) {
                intake.setPower(1);
                transfer.setPower(1);
            } else if (gamepad2.left_trigger > 0.5) {
                intake.setPower(-.8);
                transfer.setPower(-.8);
            } else if (gamepad2.y) {
                intake.setPower(.25);
            } else {
                intake.setPower(0);
                transfer.setPower(0);
            }

            if (gamepad2.right_bumper) shoot = true;
            if (gamepad2.left_bumper) shoot = false;
            if (gamepad2.dpad_down) targetShootRPM = 1000.0;
            if (gamepad2.dpad_right) targetShootRPM = 2300.0;
            if (gamepad2.dpad_left) targetShootRPM = 3000.0;
            if (gamepad2.dpad_up) targetShootRPM = 4000.0;

            if (gamepad2.a) flap.setPosition(0);    // "Flap Open"
            if (gamepad2.b) flap.setPosition(.3);   // "Flap Closed"
            if (gamepad1.a) ramp.setPosition(0);
            if (gamepad1.b) ramp.setPosition(.8);

            if (gamepad1.dpad_up) MovePower = 1.25;
            if (gamepad1.dpad_left) MovePower = .95;
            if (gamepad1.dpad_down) MovePower = .7;

            // ---------- telemetry ----------
            if (!warning.isEmpty()) telemetry.addLine(warning);
            // Team convention: x + = right, y + = forward, measured from where the robot was at START
            double dx = pose.x - startPose.x, dy = pose.y - startPose.y, h0 = startPose.heading;
            telemetry.addData("From start", "right %.2f in | forward %.2f in | turned %.1f deg (+ = left)",
                    dx * Math.sin(h0) - dy * Math.cos(h0), dx * Math.cos(h0) + dy * Math.sin(h0),
                    Math.toDegrees(Pose2d.wrap(pose.heading - h0)));
            telemetry.addData("Pose (field frame)", pose);
            telemetry.addData("Odometry", pinpoint != null ? odo.status() : "wheel encoders (no Pinpoint)");
            if (pinpoint != null) telemetry.addData("Pods", pinpoint.rawPods());
            telemetry.addData("Heading hold (G1 Y)", headingHold ? String.format("ON, holding %.1f deg", Math.toDegrees(holdHeading)) : "off");
            telemetry.addData("Field-centric (G1 BACK)", fieldCentric ? "ON (G1 right stick button = reset forward)" : "off");
            telemetry.addData("Position hold (G1 X)", positionHold ? (holdingSpot ? "ON, holding spot" : "ON, waiting for sticks to rest") : "off");
            telemetry.addData("Turret hold (G2 BACK)", turretHold ? String.format("ON, field dir %.1f deg", turretFieldDeg) : "off (locked at 0)");
            telemetry.addData("Turret ticks", turret.getCurrentPosition());
            telemetry.addData("Shooter Active", shoot);
            telemetry.addData("Target vs Actual Vel", "%.0f / %.0f", targetShootRPM, currentVelocity);
            telemetry.addData("Move Power", MovePower);
            telemetry.update();
        }
    }
}
