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
public class EncoderDriveTrain extends LinearOpMode {
    // --- TURRET TRACKING COMMENTED OUT ---
    // goBILDA 435 RPM (13.7:1) output shaft ticks/rev = 384.5, gear ratio 75:25 = 3:1
    // private static final double TURRET_TICKS_PER_DEG = (384.5 * (75.0 / 25.0)) / 360.0;
    // private static final double TURRET_MAX_DEG = 65.0;
    // private static final double TURRET_DEADBAND_DEG = 1.0;
    // private static final double TURRET_POWER = 0.12; // Very slow motor power cap
    // private static final int TURRET_MAX_STEP_TICKS = 3; // Max tick change per loop cycle
    // Set to -1.0 if positive txDeg needs to move negative turret ticks
    // private static final double TURRET_SIGN = 1.0;
    // Priority-ordered list of AprilTag IDs the turret is allowed to track
    // private static final int[] TURRET_ALLOWED_TAG_IDS = {1, 2, 3};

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
        targetShootRPM = 1000.0; // Default ticks/sec

        intake = hardwareMap.get(DcMotor.class, "Intake");
        transfer = hardwareMap.get(DcMotor.class, "Transfer");
        shooter = hardwareMap.get(DcMotorEx.class, "Shooter");
        turret = hardwareMap.get(DcMotorEx.class, "Turret");
        ramp = hardwareMap.get(Servo.class, "Ramp");
        flap = hardwareMap.get(Servo.class, "Flap");

        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);

        // Lock turret at starting zero position
        turret.setDirection(DcMotorSimple.Direction.FORWARD);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setTargetPosition(0);
        turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turret.setPower(0.3); // Actively holds position at 0 ticks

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

        // int turretMaxTicks = (int) Math.round(TURRET_MAX_DEG * TURRET_TICKS_PER_DEG);
        // int turretTargetTicks = 0;

        waitForStart();

        // Initialize timer and observer AFTER waitForStart()
        long lastTimeNanos = System.nanoTime();
        shooter_adrc.reset(shooter.getVelocity());

        while (opModeIsActive()) {
            Map<Integer, double[]> tags2D = camera.getTagInfo2D();
            Map<Integer, Pose3D> tags3D = camera.getTagInfo3D();

            long now = System.nanoTime();
            double dt = (now - lastTimeNanos) / 1e9;
            lastTimeNanos = now;

            // --- TURRET LOCKED AT 0 (TRACKING COMMENTED OUT) ---
            turret.setTargetPosition(0);
            turret.setPower(0.3);

            /*
            // --- Slow Turret Tracking (+/- 65 deg limit from forward start) ---
            double[] selectedAngles = getSelectedTagAngles(tags2D, TURRET_ALLOWED_TAG_IDS);
            int desiredTicks = turretTargetTicks;
            if (selectedAngles != null) {
                double txDeg = selectedAngles[0];
                double effectiveAngleDeg = (Math.abs(txDeg) > TURRET_DEADBAND_DEG)
                        ? clampDouble(txDeg * TURRET_SIGN, -TURRET_MAX_DEG, TURRET_MAX_DEG)
                        : 0.0;
                desiredTicks = clampInt(
                        (int) Math.round(effectiveAngleDeg * TURRET_TICKS_PER_DEG),
                        -turretMaxTicks,
                        turretMaxTicks
                );
            }

            // Slew-rate limit target ticks so motion stays slow and smooth
            int deltaTicks = clampInt(
                    desiredTicks - turretTargetTicks,
                    -TURRET_MAX_STEP_TICKS,
                    TURRET_MAX_STEP_TICKS
            );
            turretTargetTicks = clampInt(turretTargetTicks + deltaTicks, -turretMaxTicks, turretMaxTicks);

            if (turret.getMode() != DcMotor.RunMode.RUN_TO_POSITION) {
                turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            }
            turret.setTargetPosition(turretTargetTicks);
            turret.setPower(TURRET_POWER);
            */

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

            // --- Intake & Transfer (Fixed trigger syntax) ---
            if (gamepad2.right_trigger > 0.5) {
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

            // --- Shooter Toggle & Speed Presets (in ticks/sec) ---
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

            if (gamepad2.x) {
                intake.setPower(-0.5);
                transfer.setPower(-0.5);
                sleep(250);
                intake.setPower(0);
                transfer.setPower(0);
            }

            if (gamepad1.dpad_up) MovePower = 1.25;
            if (gamepad1.dpad_left) MovePower = .95;
            if (gamepad1.dpad_down) MovePower = .7;

            telemetry.addData("Shooter Active", shoot);
            telemetry.addData("Target vs Actual Vel", "%.0f / %.0f", targetShootRPM, currentVelocity);
            telemetry.addData("Turret Locked Ticks", turret.getCurrentPosition());
            telemetry.addData("Move Power", MovePower);
            telemetry.addData("Shoot power %", motorPower);
            telemetry.addData("2D", tags2D);
            telemetry.addData("3D", tags3D);
            telemetry.update();
        }
    }

    /*
    private static double[] getSelectedTagAngles(Map<Integer, double[]> tags2D, int[] allowedTagIds) {
        if (tags2D == null || tags2D.isEmpty() || allowedTagIds == null || allowedTagIds.length == 0) {
            return null;
        }
        for (int id : allowedTagIds) {
            double[] angles = tags2D.get(id);
            if (angles != null) {
                return angles;
            }
        }
        return null;
    }

    private static int clampInt(int value, int min, int max) {
        return Math.max(min, Math.min(max, value));
    }

    private static double clampDouble(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
    */
}
