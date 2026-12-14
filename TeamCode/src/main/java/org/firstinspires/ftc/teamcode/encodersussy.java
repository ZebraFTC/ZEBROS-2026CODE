package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import java.util.List;
import org.firstinspires.ftc.teamcode.Mechanisms.ADRC_driver;

@TeleOp
public class encodersussy extends LinearOpMode {

    // --- AprilTag IDs per alliance ---
    public static int[] RED_TAG_IDS  = {30, 31, 32, 33, 34, 35, 36, 37};
    public static int[] BLUE_TAG_IDS = {38, 39, 40, 41, 42, 43, 44, 45};

    private enum Alliance { RED, BLUE }
    private Alliance alliance = Alliance.RED;

    // --- Turret tuning (goBILDA 435 RPM / 13.7:1 = 384.5 ticks/rev, 75:25 = 3:1 gear ratio) ---
    private static final double TURRET_TICKS_PER_DEG = (384.5 * (75.0 / 25.0)) / 360.0;
    private static final double TURRET_MAX_DEG = 65.0;
    private static final double TURRET_DEADBAND_DEG = 1.0;
    private static final double TURRET_MAX_DEG_PER_SEC = 90.0;
    private static final double TURRET_POWER = 0.25;       // Keep low (0.15-0.30) during initial bench tests
    private static final double TURRET_KP = 0.25;          // Conservative gain to avoid oscillation
    private static final double TURRET_SIGN = 1.0;         // Flip to -1.0 if turret moves away from tag
    private static final boolean CAMERA_ON_TURRET = true;  // Limelight is mounted on the turret

    private boolean trackingEnabled = true;
    private boolean lastBack = false;

    public double MovePower;
    private Limelight3A limelight;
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
        targetShootRPM = 1000.0;

        intake = hardwareMap.get(DcMotor.class, "Intake");
        transfer = hardwareMap.get(DcMotor.class, "Transfer");
        shooter = hardwareMap.get(DcMotorEx.class, "Shooter");
        turret = hardwareMap.get(DcMotorEx.class, "Turret");
        ramp = hardwareMap.get(Servo.class, "Ramp");
        flap = hardwareMap.get(Servo.class, "Flap");

        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);

        // Turret: zero encoder at centered starting position and hold 0
        turret.setDirection(DcMotorSimple.Direction.FORWARD);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setTargetPosition(0);
        turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turret.setPower(TURRET_POWER);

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

        limelight = hardwareMap.get(Limelight3A.class, "limelight"); //
        limelight.pipelineSwitch(0); //
        limelight.start(); //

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
            telemetry.addLine("Center turret before pressing START");
            telemetry.update();
        }
        if (isStopRequested()) {
            limelight.stop();
            return;
        }

        final int[] allowedTags = (alliance == Alliance.RED) ? RED_TAG_IDS : BLUE_TAG_IDS;
        final int turretMaxTicks = (int) Math.round(TURRET_MAX_DEG * TURRET_TICKS_PER_DEG);
        int turretTargetTicks = 0;

        boolean lastX = false;
        long xReverseEndMs = 0;

        long lastTimeNanos = System.nanoTime();
        shooter_adrc.reset(shooter.getVelocity());

        while (opModeIsActive()) {
            long now = System.nanoTime();
            double dt = Math.max(1e-4, (now - lastTimeNanos) / 1e9);
            lastTimeNanos = now;

            // --- Turret tracking toggle (gamepad2 BACK) ---
            boolean back = gamepad2.back;
            if (back && !lastBack) trackingEnabled = !trackingEnabled;
            lastBack = back;

            LLResult result = limelight.getLatestResult(); //
            LLResultTypes.FiducialResult bestTag = null;

            if (result != null && result.isValid()) { //
                List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults(); //
                if (fiducials != null) {
                    for (LLResultTypes.FiducialResult tag : fiducials) {
                        if (isAllowedTag(tag.getFiducialId(), allowedTags)) { //
                            if (bestTag == null || Math.abs(tag.getTargetXDegrees()) < Math.abs(bestTag.getTargetXDegrees())) { //
                                bestTag = tag;
                            }
                        }
                    }
                }
            }

            if (trackingEnabled && bestTag != null) {
                double txDeg = bestTag.getTargetXDegrees() * TURRET_SIGN; //
                if (Math.abs(txDeg) > TURRET_DEADBAND_DEG) {
                    int desiredTicks;
                    if (CAMERA_ON_TURRET) {
                        desiredTicks = turretTargetTicks + (int) Math.round(txDeg * TURRET_KP * TURRET_TICKS_PER_DEG);
                    } else {
                        desiredTicks = (int) Math.round(txDeg * TURRET_TICKS_PER_DEG);
                    }
                    desiredTicks = clampInt(desiredTicks, -turretMaxTicks, turretMaxTicks);

                    int maxStepTicks = Math.max(1, (int) Math.round(TURRET_MAX_DEG_PER_SEC * TURRET_TICKS_PER_DEG * dt));
                    int delta = clampInt(desiredTicks - turretTargetTicks, -maxStepTicks, maxStepTicks);
                    turretTargetTicks = clampInt(turretTargetTicks + delta, -turretMaxTicks, turretMaxTicks);
                }
            }

            turret.setTargetPosition(turretTargetTicks);
            turret.setPower(TURRET_POWER);

            // --- Drivetrain ---
            double drive = -0.8 * gamepad1.left_stick_y;
            double strafe = 1.7 * gamepad1.left_stick_x;
            double turn = 0.8 * gamepad1.right_stick_x;

            double fl = drive + turn + strafe;
            double fr = drive - turn - strafe;
            double bl = drive + turn - strafe;
            double br = drive - turn + strafe;

            double maxMag = Math.max(1.0, Math.max(
                    Math.max(Math.abs(fl), Math.abs(fr)),
                    Math.max(Math.abs(bl), Math.abs(br))
            ));
            double clampedMovePower = Math.min(1.0, MovePower);

            FrontLeft.setPower((fl / maxMag) * clampedMovePower);
            FrontRight.setPower((fr / maxMag) * clampedMovePower);
            BackLeft.setPower((bl / maxMag) * clampedMovePower);
            BackRight.setPower((br / maxMag) * clampedMovePower);

            // --- ADRC Shooter Velocity Control ---
            double currentVelocity = shooter.getVelocity();
            double motorPower = 0;

            if (shoot) {
                motorPower = shooter_adrc.calculate((targetShootRPM / 60.0) * 28.0, currentVelocity, dt);
                shooter.setPower(motorPower);
            } else {
                shooter.setPower(0);
                shooter_adrc.reset(currentVelocity);
            }

            // --- Intake & Transfer ---
            long nowMs = System.currentTimeMillis();
            boolean x = gamepad2.x;
            if (x && !lastX) xReverseEndMs = nowMs + 250;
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

            if (gamepad1.dpad_up) MovePower = 1.0;
            if (gamepad1.dpad_left) MovePower = .95;
            if (gamepad1.dpad_down) MovePower = .7;

            // --- Telemetry ---
            telemetry.addData("Alliance", alliance);
            telemetry.addData("Turret tracking", trackingEnabled);
            telemetry.addData("Tag ID", bestTag != null ? bestTag.getFiducialId() : -1); //
            telemetry.addData("tx (deg)", bestTag != null ? bestTag.getTargetXDegrees() : 0.0); //
            telemetry.addData("Turret target/actual", "%d / %d",
                    turretTargetTicks, turret.getCurrentPosition());
            telemetry.addData("Shooter Active", shoot);
            telemetry.addData("Target vs Actual Vel", "%.0f / %.0f", targetShootRPM, currentVelocity);
            telemetry.addData("Move Power", MovePower);
            telemetry.addData("Shoot power %", motorPower);
            telemetry.update();
        }

        limelight.stop();
    }

    private static boolean isAllowedTag(int id, int[] allowedIds) {
        if (allowedIds == null) return false;
        for (int allowed : allowedIds) {
            if (allowed == id) return true;
        }
        return false;
    }

    private static int clampInt(int v, int min, int max) {
        return Math.max(min, Math.min(max, v));
    }
}