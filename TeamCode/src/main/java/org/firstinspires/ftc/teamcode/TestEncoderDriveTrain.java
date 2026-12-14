package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.Mechanisms.ADRC_driver;
import org.firstinspires.ftc.teamcode.Mechanisms.Camera;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import java.util.Map;

@TeleOp
public class TestEncoderDriveTrain extends LinearOpMode {

    // --- AprilTag IDs per alliance ---
    public static int[] RED_TAG_IDS  = {30, 31, 32, 33, 34, 35, 36, 37};
    public static int[] BLUE_TAG_IDS = {38, 39, 40, 41, 42, 43, 44, 45};

    private enum Alliance { RED, BLUE }
    private Alliance alliance = Alliance.RED;

    // --- Turret tuning ---
    // goBILDA 435 RPM (13.7:1) output shaft ticks/rev = 384.5, gear ratio 75:25 = 3:1
    private static final double TURRET_TICKS_PER_DEG = (384.5 * (75.0 / 25.0)) / 360.0;
    private static final double TURRET_MAX_DEG = 65.0;
    private static final double TURRET_DEADBAND_DEG = 1.0;
    private static final double TURRET_POWER = 0.35;
    private static final double TURRET_KP = 0.6;          // fraction of error corrected per loop
    private static final int TURRET_MAX_STEP_TICKS = 6;   // slew limit per loop
    private static final double TURRET_SIGN = 1.0;        // set to -1.0 if turret turns away from the tag
    private static final boolean CAMERA_ON_TURRET = true; // false if camera is fixed to the chassis

    private boolean trackingEnabled = true;
    private boolean lastBack = false;

    public double MovePower;
    private Camera camera;
    boolean shoot;
    public double targetShootRPM;

    public DcMotorEx FrontLeft, FrontRight, BackLeft, BackRight;
    public DcMotorEx turret;
    public Servo flap, ramp;
    public DcMotor intake, transfer;
    public DcMotorEx shooter;

    @Override
    public void runOpMode() {
        shoot = false;
        MovePower = .95;
        targetShootRPM = 1000.0; // Default

        intake = hardwareMap.get(DcMotor.class, "Intake");
        transfer = hardwareMap.get(DcMotor.class, "Transfer");
        shooter = hardwareMap.get(DcMotorEx.class, "Shooter");
        turret = hardwareMap.get(DcMotorEx.class, "Turret");
        ramp = hardwareMap.get(Servo.class, "Ramp");
        flap = hardwareMap.get(Servo.class, "Flap");

        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);

        // Turret: zero the encoder at the starting (centered) position and hold it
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

        FrontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        FrontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        BackLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        BackRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        FrontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BackRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        FrontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BackLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        FrontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        BackLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        ramp.setPosition(.8);

        camera = new Camera(hardwareMap, 0);
        camera.start();

        ADRC_driver shooter_adrc = new ADRC_driver(
                4000.0, // b0: tune based on flywheel acceleration
                40.0,   // omegaO: observer bandwidth
                10.0    // omegaC: controller bandwidth
        );

        // --- Alliance selection during init (gamepad1 bumpers) ---
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.left_bumper) alliance = Alliance.RED;
            if (gamepad1.right_bumper) alliance = Alliance.BLUE;

            telemetry.addLine("Select alliance: LEFT BUMPER = RED, RIGHT BUMPER = BLUE");
            telemetry.addData("Alliance", alliance);
            telemetry.addLine("Make sure the turret is centered before pressing START");
            telemetry.update();
        }
        if (isStopRequested()) return;

        final int[] allowedTags = (alliance == Alliance.RED) ? RED_TAG_IDS : BLUE_TAG_IDS;
        final int turretMaxTicks = (int) Math.round(TURRET_MAX_DEG * TURRET_TICKS_PER_DEG);
        int turretTargetTicks = 0;

        // Non-blocking reverse timer for gamepad2.x
        boolean lastX = false;
        long xReverseEndMs = 0;

        // Initialize timer and observer AFTER start
        long lastTimeNanos = System.nanoTime();
        shooter_adrc.reset(shooter.getVelocity());

        while (opModeIsActive()) {
            Map<Integer, double[]> tags2D = camera.getTagInfo2D();
            Map<Integer, Pose3D> tags3D = camera.getTagInfo3D();

            long now = System.nanoTime();
            double dt = (now - lastTimeNanos) / 1e9;
            lastTimeNanos = now;

            // --- Turret tracking (toggle with gamepad2 BACK) ---
            boolean back = gamepad2.back;
            if (back && !lastBack) trackingEnabled = !trackingEnabled;
            lastBack = back;

            double[] angles = getSelectedTagAngles(tags2D, allowedTags);

            if (trackingEnabled && angles != null) {
                double txDeg = angles[0] * TURRET_SIGN;

                if (Math.abs(txDeg) > TURRET_DEADBAND_DEG) {
                    int desiredTicks;
                    if (CAMERA_ON_TURRET) {
                        // tx is leftover error relative to where the turret already points
                        desiredTicks = turret.getCurrentPosition()
                                + (int) Math.round(txDeg * TURRET_KP * TURRET_TICKS_PER_DEG);
                    } else {
                        // tx is relative to robot heading, so it IS the turret angle
                        desiredTicks = (int) Math.round(txDeg * TURRET_TICKS_PER_DEG);
                    }
                    desiredTicks = clampInt(desiredTicks, -turretMaxTicks, turretMaxTicks);

                    int delta = clampInt(desiredTicks - turretTargetTicks,
                            -TURRET_MAX_STEP_TICKS, TURRET_MAX_STEP_TICKS);
                    turretTargetTicks = clampInt(turretTargetTicks + delta,
                            -turretMaxTicks, turretMaxTicks);
                }
            }
            // No tag seen (or tracking off): hold the last target

            turret.setTargetPosition(turretTargetTicks);
            turret.setPower(TURRET_POWER);

            // --- Drivetrain ---
            double drive = -0.8 * gamepad1.left_stick_y;
            double strafe = 1.7 * gamepad1.left_stick_x;
            double turn = 0.8 * gamepad1.right_stick_x;

            float FLPower = (float) (drive + turn + strafe);
            float FRPower = (float) (drive - turn - strafe);
            float BLPower = (float) (drive + turn - strafe);
            float BRPower = (float) (drive - turn + strafe);

            FrontLeft.setPower(FLPower * MovePower);
            FrontRight.setPower(FRPower * MovePower);
            BackLeft.setPower(BLPower * MovePower);
            BackRight.setPower(BRPower * MovePower);

            // --- ADRC Shooter Velocity Control ---
            double currentVelocity = shooter.getVelocity();
            double motorPower = 0;

            if (shoot) {
                motorPower = shooter_adrc.calculate((targetShootRPM / 60.0) * 28.0, currentVelocity, dt);
                shooter.setPower(motorPower);
            } else {
                shooter.setPower(0);
                shooter_adrc.reset(currentVelocity); // Prevent windup while off
            }

            // --- Intake & Transfer ---
            long nowMs = System.currentTimeMillis();
            boolean x = gamepad2.x;
            if (x && !lastX) xReverseEndMs = nowMs + 250; // short reverse pulse (non-blocking)
            lastX = x;

            if (nowMs < xReverseEndMs) {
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
                transfer.setPower(0);
            } else {
                intake.setPower(0);
                transfer.setPower(0);
            }

            // --- Shooter Toggle & Speed Presets ---
            if (gamepad2.right_bumper) shoot = true;
            if (gamepad2.left_bumper) shoot = false;

            if (gamepad2.dpad_down) targetShootRPM = 1000.0;
            if (gamepad2.dpad_right) targetShootRPM = 2300.0;
            if (gamepad2.dpad_left) targetShootRPM = 3000.0;
            if (gamepad2.dpad_up) targetShootRPM = 4000.0;

            // --- Servos & Drive Speed ---
            if (gamepad2.a) {
                flap.setPosition(0);
                telemetry.addLine("Flap Open");
            }
            if (gamepad2.b) {
                flap.setPosition(.3);
                telemetry.addLine("Flap Closed");
            }
            if (gamepad1.a) ramp.setPosition(0);
            if (gamepad1.b) ramp.setPosition(.8);

            if (gamepad1.dpad_up) MovePower = 1.25;
            if (gamepad1.dpad_left) MovePower = .95;
            if (gamepad1.dpad_down) MovePower = .7;

            // --- Telemetry ---
            telemetry.addData("Alliance", alliance);
            telemetry.addData("Turret tracking", trackingEnabled);
            telemetry.addData("Tag visible", angles != null);
            telemetry.addData("Turret target/actual", "%d / %d",
                    turretTargetTicks, turret.getCurrentPosition());
            telemetry.addData("Shooter Active", shoot);
            telemetry.addData("Target vs Actual Vel", "%.0f / %.0f", targetShootRPM, currentVelocity);
            telemetry.addData("Move Power", MovePower);
            telemetry.addData("Shoot power %", motorPower);
            telemetry.addData("2D", tags2D);
            telemetry.addData("3D", tags3D);
            telemetry.update();
        }
    }

    // Of all allowed tags currently visible, track the one closest to center
    private static double[] getSelectedTagAngles(Map<Integer, double[]> tags2D, int[] allowedIds) {
        if (tags2D == null || tags2D.isEmpty() || allowedIds == null) return null;
        double[] best = null;
        for (int id : allowedIds) {
            double[] a = tags2D.get(id);
            if (a != null && (best == null || Math.abs(a[0]) < Math.abs(best[0]))) best = a;
        }
        return best;
    }

    private static int clampInt(int v, int min, int max) {
        return Math.max(min, Math.min(max, v));
    }
}