package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.teamcode.odometry.FieldConstants;
import org.firstinspires.ftc.teamcode.odometry.MecanumEncoderLocalizer;
import org.firstinspires.ftc.teamcode.odometry.Pose2d;
import org.firstinspires.ftc.teamcode.odometry.PoseAimer;

/**
 * "Zebros Odometry Test": a tuning tool for the odometry skeleton. It is NOT the match TeleOp and doesn't
 * touch the turret, shooter or intake. Drive slowly with gamepad1 (or push the robot by hand) and watch the pose.
 *
 * Calibrating MecanumEncoderLocalizer:
 *   1. Press A to zero. Push the robot straight forward 48 in. "Wheel inches fwd" should say 48.
 *      If not: TICKS_PER_IN = (ticks shown) / 48.
 *   2. Press A. Push it straight sideways 48 in. Set STRAFE_MULTIPLIER = 48 / "Wheel inches left (raw)".
 *   3. Press A. Turn the robot 5 full turns in place. With the IMU on, "IMU heading" should say ~0 and
 *      "Wheel-only heading" tells you TURN_RADIUS_IN: new value = old value * (wheel turns) / 5.
 *   4. Drive a loop and come back to the start. "Pose" should be within a couple of inches of where it began.
 * B = set the pose to the RED start spot from FieldConstants, so "Aim" shows what the auto would do there.
 */
@TeleOp(name = "Zebros Odometry Test", group = "Zebros Test")
public class ZebrosOdometryTest extends LinearOpMode {
    public static RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO = RevHubOrientationOnRobot.LogoFacingDirection.UP;
    public static RevHubOrientationOnRobot.UsbFacingDirection HUB_USB = RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;
    public static double DRIVE_SCALE = 0.4;

    @Override
    public void runOpMode() {
        DcMotorEx fl = hardwareMap.get(DcMotorEx.class, "FL"), fr = hardwareMap.get(DcMotorEx.class, "FR");
        DcMotorEx bl = hardwareMap.get(DcMotorEx.class, "BL"), br = hardwareMap.get(DcMotorEx.class, "BR");
        DcMotorEx[] all = {fl, fr, bl, br};
        for (DcMotorEx m : all) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        fl.setDirection(DcMotorSimple.Direction.REVERSE);
        bl.setDirection(DcMotorSimple.Direction.REVERSE);

        IMU imu = hardwareMap.tryGet(IMU.class, "imu");
        if (imu != null) {
            imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(HUB_LOGO, HUB_USB)));
            imu.resetYaw();
        }
        MecanumEncoderLocalizer withImu = new MecanumEncoderLocalizer(fl, fr, bl, br, imu);
        MecanumEncoderLocalizer wheelsOnly = new MecanumEncoderLocalizer(fl, fr, bl, br, null);
        int[] zero = ticks(all);

        waitForStart();
        while (opModeIsActive()) {
            if (gamepad1.a) {
                zero = ticks(all);
                withImu.setPose(new Pose2d(0, 0, 0));
                wheelsOnly.setPose(new Pose2d(0, 0, 0));
            }
            if (gamepad1.b) {
                withImu.setPose(FieldConstants.start(true));
                wheelsOnly.setPose(FieldConstants.start(true));
            }
            withImu.update();
            wheelsOnly.update();

            double f = -gamepad1.left_stick_y * DRIVE_SCALE, s = gamepad1.left_stick_x * DRIVE_SCALE, t = gamepad1.right_stick_x * DRIVE_SCALE;
            fl.setPower(f + t + s);
            fr.setPower(f - t - s);
            bl.setPower(f + t - s);
            br.setPower(f - t + s);

            int[] n = ticks(all);
            double tpi = MecanumEncoderLocalizer.TICKS_PER_IN;
            double dFl = (n[0] - zero[0]) / tpi, dFr = (n[1] - zero[1]) / tpi, dBl = (n[2] - zero[2]) / tpi, dBr = (n[3] - zero[3]) / tpi;
            Pose2d p = withImu.getPose();
            telemetry.addData("Pose (IMU + wheels)", p);
            telemetry.addData("Localizer", withImu.status());
            telemetry.addData("Wheel-only heading", "%.1f deg (%.2f turns)", wheelsOnly.getPose().headingDeg(),
                    wheelsOnly.getPose().headingDeg() / 360.0);
            telemetry.addData("Wheel inches fwd", "%.2f (avg ticks %.0f)", (dFl + dFr + dBl + dBr) / 4, (n[0] + n[1] + n[2] + n[3] - zero[0] - zero[1] - zero[2] - zero[3]) / 4.0);
            telemetry.addData("Wheel inches left (raw)", "%.2f", (-dFl + dFr + dBl - dBr) / 4);
            telemetry.addData("Ticks", "FL %d | FR %d | BL %d | BR %d", n[0], n[1], n[2], n[3]);
            telemetry.addData("Aim (RED goal)", PoseAimer.solve(p, null, FieldConstants.goalX(true), FieldConstants.goalY(true)));
            telemetry.addLine("A = zero | B = put pose at the RED start spot");
            telemetry.update();
        }
    }

    private static int[] ticks(DcMotorEx[] m) {
        return new int[]{m[0].getCurrentPosition(), m[1].getCurrentPosition(), m[2].getCurrentPosition(), m[3].getCurrentPosition()};
    }
}
