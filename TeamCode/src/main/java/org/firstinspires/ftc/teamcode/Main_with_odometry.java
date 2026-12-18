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
import org.firstinspires.ftc.teamcode.odometry.PoseAimer;

@TeleOp
public class Main_with_odometry extends LinearOpMode {
    public static RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO = RevHubOrientationOnRobot.LogoFacingDirection.UP;
    public static RevHubOrientationOnRobot.UsbFacingDirection HUB_USB = RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

    // --- TURRET CONSTANTS (from EncoderDriveTrain) ---
    // goBILDA 435 RPM (13.7:1) output shaft ticks/rev = 384.5, gear ratio 75:25 = 3:1
    final double TURRET_TICKS_PER_DEG = (384.5 * (75.0 / 25.0)) / 360.0;
    final double TURRET_MAX_DEG = 65.0;
    final double TURRET_TEST_POWER = 0.12; // Slow power for initial testing
    final double TURRET_SIGN = 1.0;       // Flip to -1.0 if positive angle needs negative ticks

    //some varables
    public double MovePower;
    boolean shoot;
    boolean turretTracking;
    boolean prevRightStickButton;
    public double targetShootRPM;
    public Pose2d robotPose;

    //drive motors
    public DcMotorEx FrontLeft, FrontRight, BackLeft, BackRight;

    //other motors
    public DcMotorEx turret;

    public DcMotor intake, transfer;
    public DcMotorEx shooter;

    //servos
    public Servo flap, ramp;

    @Override
    public void runOpMode() {

        //drive motors
        FrontLeft = hardwareMap.get(DcMotorEx.class, "FL");
        FrontRight = hardwareMap.get(DcMotorEx.class, "FR");
        BackLeft = hardwareMap.get(DcMotorEx.class, "BL");
        BackRight = hardwareMap.get(DcMotorEx.class, "BR");
        DcMotorEx[] allDrive = {FrontLeft, FrontRight, BackLeft, BackRight};
        //other motors
        intake = hardwareMap.get(DcMotor.class, "Intake");
        transfer = hardwareMap.get(DcMotor.class, "Transfer");
        shooter = hardwareMap.get(DcMotorEx.class, "Shooter");
        turret = hardwareMap.get(DcMotorEx.class, "Turret");
        //encoders
        for (DcMotorEx m : allDrive) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        //brake
        FrontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BackRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        FrontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BackLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        //direction
        FrontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        BackLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        turret.setDirection(DcMotorSimple.Direction.FORWARD);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setTargetPosition(0);
        turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turret.setPower(0.3);

        //servos
        ramp = hardwareMap.get(Servo.class, "Ramp");
        flap = hardwareMap.get(Servo.class, "Flap");

        //imu & localizer
        IMU imu = hardwareMap.tryGet(IMU.class, "imu");
        if (imu != null) {
            imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(HUB_LOGO, HUB_USB)));
            imu.resetYaw();
        }
        MecanumEncoderLocalizer localizer = new MecanumEncoderLocalizer(
                FrontLeft, FrontRight, BackLeft, BackRight, imu
        );

        //defalts
        shoot = false;
        turretTracking = false;
        prevRightStickButton = false;
        MovePower = .95;
        targetShootRPM = 1000.0;
        robotPose = FieldConstants.start(true);
        localizer.setPose(robotPose);
        int[] zeroDriveTicks = driveTicks(allDrive);

        //shooter adrc
        ADRC_driver shooter_adrc = new ADRC_driver(
                4000.0, // b0: tune based on flywheel acceleration
                40.0,   // omegaO: observer bandwidth
                10.0    // omegaC: controller bandwidth
        );

        waitForStart();

        //adrc on
        long lastTimeNanos = System.nanoTime();
        shooter_adrc.reset(shooter.getVelocity());

        while (opModeIsActive()) {

            long now = System.nanoTime();
            double dt = (now - lastTimeNanos) / 1e9;
            lastTimeNanos = now;

            // -------- SHOOTER --------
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

            //shoot on/off
            if (gamepad2.right_bumper) shoot = true;
            if (gamepad2.left_bumper) shoot = false;

            //shoot speed
            if (gamepad2.dpad_down) targetShootRPM = 1000.0;
            if (gamepad2.dpad_right) targetShootRPM = 2300.0;
            if (gamepad2.dpad_left) targetShootRPM = 3000.0;
            if (gamepad2.dpad_up) targetShootRPM = 4000.0;


            // -------- Drivetrain & Odometry --------

            if (gamepad1.a) {
                zeroDriveTicks = driveTicks(allDrive);
                localizer.setPose(new Pose2d(0, 0, 0));
            }

            //input
            double drive = -0.8 * gamepad1.left_stick_y;
            double strafe = 1.7 * gamepad1.left_stick_x;
            double turn = 0.8 * gamepad1.right_stick_x;

            //calc
            float FLPower = (float) (drive + turn + strafe);
            float FRPower = (float) (drive - turn - strafe);
            float BLPower = (float) (drive + turn - strafe);
            float BRPower = (float) (drive - turn + strafe);

            //output
            FrontLeft.setPower(FLPower * MovePower);
            FrontRight.setPower(FRPower * MovePower);
            BackLeft.setPower(BLPower * MovePower);
            BackRight.setPower(BRPower * MovePower);

            localizer.update();
            robotPose = localizer.getPose();

            //speed
            if (gamepad1.dpad_up) MovePower = 1.25;
            if (gamepad1.dpad_left) MovePower = .95;
            if (gamepad1.dpad_down) MovePower = .7;


            // -------- Turret --------

            boolean rightStickPressed = gamepad2.right_stick_button;
            if (rightStickPressed && !prevRightStickButton) {
                turretTracking = !turretTracking;
            }
            prevRightStickButton = rightStickPressed;

            double turretAimAngle = 0.0;
            // RED goal coordinates from FieldConstants
            double targetX = FieldConstants.goalX(true);
            double targetY = FieldConstants.goalY(true);

            if (turretTracking) {
                PoseAimer.Solution aimSolution = PoseAimer.solve(robotPose, null, targetX, targetY);
                turretAimAngle = aimSolution.turretDeg;

                // --- AIM TO turretAimAngle
                if (Math.abs(turretAimAngle) <= TURRET_MAX_DEG) {
                    int targetTicks = (int) Math.round(turretAimAngle * TURRET_SIGN * TURRET_TICKS_PER_DEG);
                    if (turret.getMode() != DcMotor.RunMode.RUN_TO_POSITION) {
                        turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                    }
                    turret.setTargetPosition(targetTicks);
                    turret.setPower(TURRET_TEST_POWER);
                }
            }


            // -------- Other Motors --------

            //intake and trasfer
            if (gamepad2.right_trigger > 0.5) { //main intake
                intake.setPower(1);
                transfer.setPower(1);
            } else if (gamepad2.left_trigger > 0.5) { //outtake
                intake.setPower(-.8);
                transfer.setPower(-.8);
            } else if (gamepad2.y) { //driving intake
                intake.setPower(.45);
            } else { //else turn off
                intake.setPower(0);
                transfer.setPower(0);
            }
            //idk what this is -from old code
            if (gamepad2.x) {
                intake.setPower(-0.5);
                transfer.setPower(-0.5);
                sleep(250);
                intake.setPower(0);
                transfer.setPower(0);
            }

            //servos

            //flap
            if (gamepad2.a) { //flap open
                flap.setPosition(0);
            }
            if (gamepad2.b) { //flap closed
                flap.setPosition(.3);
            }

            //ramp
            if (gamepad1.a) ramp.setPosition(0);
            if (gamepad1.b) ramp.setPosition(.8);

            int[] curTicks = driveTicks(allDrive);
            double tpi = MecanumEncoderLocalizer.TICKS_PER_IN;
            double dFl = (curTicks[0] - zeroDriveTicks[0]) / tpi;
            double dFr = (curTicks[1] - zeroDriveTicks[1]) / tpi;
            double dBl = (curTicks[2] - zeroDriveTicks[2]) / tpi;
            double dBr = (curTicks[3] - zeroDriveTicks[3]) / tpi;

            telemetry.addData("Pose", robotPose.toString());
            telemetry.addData("Wheel inches fwd", "%.2f", (dFl + dFr + dBl + dBr) / 4.0);
            telemetry.addData("Wheel inches left (raw)", "%.2f", (-dFl + dFr + dBl - dBr) / 4.0);
            telemetry.addData("Turret Tracking", turretTracking);
            telemetry.addData("Turret Aim Deg", "%.1f", turretAimAngle);
            telemetry.addData("Shooter Active", shoot);
            telemetry.addData("Target vs Actual Vel", "%.0f / %.0f", targetShootRPM, currentVelocity);
            telemetry.addData("Turret Locked Ticks", turret.getCurrentPosition());
            telemetry.addData("Move Power", MovePower);
            telemetry.addData("Shoot power %", motorPower);
            telemetry.update();

        }
    }

    private static int[] driveTicks(DcMotorEx[] m) {
        return new int[]{
                m[0].getCurrentPosition(),
                m[1].getCurrentPosition(),
                m[2].getCurrentPosition(),
                m[3].getCurrentPosition()
        };
    }
}
