package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Mechanisms.ADRC_driver;
import org.firstinspires.ftc.teamcode.odometry.FieldConstants;
import org.firstinspires.ftc.teamcode.odometry.MecanumEncoderLocalizer;
import org.firstinspires.ftc.teamcode.odometry.Pose2d;

@TeleOp
public class TestEncoderDriveTrain extends LinearOpMode {

    private enum Alliance { RED, BLUE }
    private Alliance alliance = Alliance.RED;

    // --- IMU orientation (same as ZebrosOdometryTest) ---
    public static RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO = RevHubOrientationOnRobot.LogoFacingDirection.UP;
    public static RevHubOrientationOnRobot.UsbFacingDirection HUB_USB = RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

    // --- Turret tuning ---
    // goBILDA 435 RPM (13.7:1) output shaft ticks/rev = 384.5, gear ratio 75:25 = 3:1
    private static final double TURRET_TICKS_PER_DEG = (384.5 * (75.0 / 25.0)) / 360.0;
    private static final double TURRET_MAX_DEG = 65.0;
    private static final double TURRET_SIGN = 1.0;          // set to -1.0 if it aims the wrong direction
    private static final double TURRET_OFFSET_DEG = 0.0;    // turret zero vs robot front, if mounted off-center
    private static final double TRIM_RATE_DEG = 0.4;        // gamepad2 right stick trim speed per loop

    // Turret motor controller (replaces RUN_TO_POSITION)
    private static final double TURRET_POWER = 0.8;         // max power
    private static final double TURRET_KP = 0.012;          // power per tick of error
    private static final double TURRET_MIN_POWER = 0.08;    // overcomes friction
    private static final int TURRET_TICK_DEADBAND = 3;      // stop when this close
    private static final double TURRET_POWER_SIGN = 1.0;    // set to -1.0 if it runs away to the limit

    private boolean trackingEnabled = true;
    private boolean lastBack = false;

    public double MovePower;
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

        // Turret: zero the encoder at the starting (centered) position, then drive with raw power
        turret.setDirection(DcMotorSimple.Direction.FORWARD);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        FrontLeft = hardwareMap.get(DcMotorEx.class, "FL");
        FrontRight = hardwareMap.get(DcMotorEx.class, "FR");
        BackLeft = hardwareMap.get(DcMotorEx.class, "BL");
        BackRight = hardwareMap.get(DcMotorEx.class, "BR");

        // Reset encoders like the odometry test does, so the localizer starts clean
        DcMotorEx[] drive4 = {FrontLeft, FrontRight, BackLeft, BackRight};
        for (DcMotorEx m : drive4) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        FrontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        BackLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        ramp.setPosition(.8);

        // --- Odometry (same setup as ZebrosOdometryTest) ---
        IMU imu = hardwareMap.tryGet(IMU.class, "imu");
        if (imu != null) {
            imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(HUB_LOGO, HUB_USB)));
            imu.resetYaw();
        }
        MecanumEncoderLocalizer localizer =
                new MecanumEncoderLocalizer(FrontLeft, FrontRight, BackLeft, BackRight, imu);

        ADRC_driver shooter_adrc = new ADRC_driver(
                4000.0, // b0
                40.0,   // omegaO
                10.0    // omegaC
        );

        // --- Alliance selection during init (gamepad1 bumpers) ---
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.left_bumper) alliance = Alliance.RED;
            if (gamepad1.right_bumper) alliance = Alliance.BLUE;

            telemetry.addLine("Select alliance: LEFT BUMPER = RED, RIGHT BUMPER = BLUE");
            telemetry.addData("Alliance", alliance);
            telemetry.addLine("Place robot on its start spot, turret centered, before pressing START");
            telemetry.update();
        }
        if (isStopRequested()) return;

        final boolean isRed = (alliance == Alliance.RED);
        final double goalX = FieldConstants.goalX(isRed);
        final double goalY = FieldConstants.goalY(isRed);
        final int turretMaxTicks = (int) Math.round(TURRET_MAX_DEG * TURRET_TICKS_PER_DEG);
        int turretTargetTicks = 0;
        double trimDeg = 0;

        // Robot starts on the alliance start spot
        localizer.setPose(FieldConstants.start(isRed));

        boolean lastX = false;
        long xReverseEndMs = 0;

        long lastTimeNanos = System.nanoTime();
        shooter_adrc.reset(shooter.getVelocity());

        while (opModeIsActive()) {
            long now = System.nanoTime();
            double dt = (now - lastTimeNanos) / 1e9;
            lastTimeNanos = now;

            // --- Odometry ---
            // gamepad1 BACK: re-set the pose to the start spot (fixes drift; robot must be on that spot)
            if (gamepad1.back) localizer.setPose(FieldConstants.start(isRed));
            localizer.update();
            Pose2d pose = localizer.getPose();

            double robotX = poseX(pose);
            double robotY = poseY(pose);
            double headingDeg = pose.headingDeg();

            // --- Turret aiming from odometry (toggle with gamepad2 BACK) ---
            boolean back = gamepad2.back;
            if (back && !lastBack) trackingEnabled = !trackingEnabled;
            lastBack = back;

            // Manual trim with gamepad2 right stick X to fine-tune the aim
            if (Math.abs(gamepad2.right_stick_x) > 0.15) {
                trimDeg += gamepad2.right_stick_x * TRIM_RATE_DEG;
            }

            double fieldAngleToGoalDeg = Math.toDegrees(Math.atan2(goalY - robotY, goalX - robotX));
            double relativeDeg = normalizeDeg(fieldAngleToGoalDeg - headingDeg);
            double desiredTurretDeg = relativeDeg * TURRET_SIGN + TURRET_OFFSET_DEG + trimDeg;
            desiredTurretDeg = clampDouble(desiredTurretDeg, -TURRET_MAX_DEG, TURRET_MAX_DEG);

            int turretPos = turret.getCurrentPosition();

            if (trackingEnabled) {
                turretTargetTicks = (int) Math.round(desiredTurretDeg * TURRET_TICKS_PER_DEG);
            }
            // Tracking off: hold the last target

            turretTargetTicks = clampInt(turretTargetTicks, -turretMaxTicks, turretMaxTicks);

            // TEST ONLY: force a fixed target to check the controller without odometry.
            // Click gamepad1 left stick = +30 deg, right stick = -30 deg. Delete once confirmed.
            if (gamepad1.left_stick_button) turretTargetTicks = (int) Math.round(30 * TURRET_TICKS_PER_DEG);
            if (gamepad1.right_stick_button) turretTargetTicks = (int) Math.round((relativeDeg * TURRET_SIGN + TURRET_OFFSET_DEG + trimDeg) * TURRET_TICKS_PER_DEG);

            // Simple proportional controller on raw motor power
            int turretError = turretTargetTicks - turretPos;
            double turretCmd = 0;
            if (Math.abs(turretError) > TURRET_TICK_DEADBAND) {
                turretCmd = TURRET_KP * turretError;
                turretCmd += Math.signum(turretCmd) * TURRET_MIN_POWER;
                turretCmd = clampDouble(turretCmd, -TURRET_POWER, TURRET_POWER);
            }
            turretCmd *= TURRET_POWER_SIGN;
            turret.setPower(turretCmd);

            // TEST ONLY: manual turret spin, overrides the controller while held.
            // Hold gamepad1 X or Y to check the motor and encoder. Delete once confirmed.
            if (gamepad1.x) turret.setPower(0.3);
            else if (gamepad1.y) turret.setPower(-0.3);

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

            if (gamepad1.dpad_up) MovePower = 1.25;
            if (gamepad1.dpad_left) MovePower = .95;
            if (gamepad1.dpad_down) MovePower = .7;

            // --- Telemetry ---
            telemetry.addData("Alliance", alliance);
            telemetry.addData("Pose", pose);
            telemetry.addData("Localizer", localizer.status());
            telemetry.addData("Goal", "%.1f, %.1f", goalX, goalY);
            telemetry.addData("Turret aim (gamepad2 BACK toggles)", trackingEnabled);
            telemetry.addData("Field angle to goal", "%.1f deg", fieldAngleToGoalDeg);
            telemetry.addData("Raw relative angle", "%.1f deg", relativeDeg);
            telemetry.addData("Desired turret angle", "%.1f deg (trim %.1f)", desiredTurretDeg, trimDeg);
            telemetry.addData("Turret target/actual", "%d / %d", turretTargetTicks, turretPos);
            telemetry.addData("Turret cmd power", "%.2f (error %d)", turretCmd, turretError);
            telemetry.addData("Shooter Active", shoot);
            telemetry.addData("Target vs Actual Vel", "%.0f / %.0f", targetShootRPM, currentVelocity);
            telemetry.addData("Move Power", MovePower);
            telemetry.addData("Shoot power %", motorPower);
            telemetry.addLine("gamepad1 BACK = reset pose | X/Y = manual turret | stick clicks = +/-30 deg test");
            telemetry.update();
        }
    }

    // ---- Pose accessors: the only place that depends on how Pose2d exposes x and y ----
    // If Pose2d uses getters instead of public fields, change these to p.getX() / p.getY()
    // (or p.x() / p.y()).
    private static double poseX(Pose2d p) { return p.x; }
    private static double poseY(Pose2d p) { return p.y; }

    // Wrap an angle into [-180, 180]
    private static double normalizeDeg(double a) {
        while (a > 180) a -= 360;
        while (a < -180) a += 360;
        return a;
    }

    private static int clampInt(int v, int min, int max) {
        return Math.max(min, Math.min(max, v));
    }

    private static double clampDouble(double v, double min, double max) {
        return Math.max(min, Math.min(max, v));
    }
}