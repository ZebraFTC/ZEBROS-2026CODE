package org.firstinspires.ftc.teamcode.odometry;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * Odometry from the 4 drive wheel encoders, with the Control Hub IMU for heading if we have it.
 * This is the one we can use RIGHT NOW (no new hardware). It drifts more than dead wheels because mecanum
 * wheels slip, especially when strafing, so keep moves short or correct it with the Limelight.
 *
 * The motors must already have their directions set (FL and BL reversed, same as TeleOp), so that
 * driving forward makes all 4 encoders count up.
 *
 * CALIBRATE (use the "Zebros Odometry Test" OpMode):
 *   TICKS_PER_IN      push the robot straight forward 48 in, "forward" should read 48.
 *   STRAFE_MULTIPLIER push it sideways 48 in, change this until "left/right" reads 48 (wheels slip, ~0.8-0.9).
 *   TURN_RADIUS_IN    with the IMU unplugged/off, spin 5 full turns, change this until heading says 1800 deg.
 */
public class MecanumEncoderLocalizer implements Localizer {
    public static double TICKS_PER_IN = 537.7 / (Math.PI * 104.0 / 25.4); // goBILDA 312 rpm, 104 mm wheels = 41.6
    public static double STRAFE_MULTIPLIER = 0.85;   // PLACEHOLDER until measured
    public static double TURN_RADIUS_IN = 15.0;      // half wheelbase + half track width. PLACEHOLDER until measured
    // If the IMU and the wheels disagree about how far we turned by more than this, stop trusting the IMU
    // (usually means the hub orientation in the code is wrong).
    public static double IMU_DISAGREE_DEG = 25.0;

    private final DcMotorEx fl, fr, bl, br;
    private IMU imu;   // null = wheels only
    private boolean useImu;
    private String status = "ok";

    private int lastFl, lastFr, lastBl, lastBr;
    private double imuOffset = 0;       // field heading = imu yaw + imuOffset
    private double lastImuYaw = 0;
    private double imuTurnSum = 0, wheelTurnSum = 0;

    private double x, y, heading;
    private double vx, vy, vh;
    private long lastNanos = 0;

    public MecanumEncoderLocalizer(DcMotorEx fl, DcMotorEx fr, DcMotorEx bl, DcMotorEx br, IMU imu) {
        this.fl = fl;
        this.fr = fr;
        this.bl = bl;
        this.br = br;
        this.imu = imu;
        this.useImu = imu != null;
        if (imu == null) status = "wheels only (no IMU)";
        readEncoders();
        if (useImu) lastImuYaw = imuYaw();
    }

    private void readEncoders() {
        lastFl = fl.getCurrentPosition();
        lastFr = fr.getCurrentPosition();
        lastBl = bl.getCurrentPosition();
        lastBr = br.getCurrentPosition();
    }

    private double imuYaw() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }

    @Override
    public void update() {
        int a = fl.getCurrentPosition(), b = fr.getCurrentPosition(), c = bl.getCurrentPosition(), d = br.getCurrentPosition();
        double dFl = (a - lastFl) / TICKS_PER_IN, dFr = (b - lastFr) / TICKS_PER_IN;
        double dBl = (c - lastBl) / TICKS_PER_IN, dBr = (d - lastBr) / TICKS_PER_IN;
        lastFl = a; lastFr = b; lastBl = c; lastBr = d;

        // mecanum forward kinematics (robot frame: forward, left, counterclockwise)
        double dForward = (dFl + dFr + dBl + dBr) / 4.0;
        double dLeft = (-dFl + dFr + dBl - dBr) / 4.0 * STRAFE_MULTIPLIER;
        double dTurnWheels = (-dFl + dFr - dBl + dBr) / (4.0 * TURN_RADIUS_IN);
        wheelTurnSum += dTurnWheels;

        double dTurn = dTurnWheels;
        if (useImu) {
            double yaw = imuYaw();
            double dImu = Pose2d.wrap(yaw - lastImuYaw);
            lastImuYaw = yaw;
            imuTurnSum += dImu;
            if (Math.abs(Math.toDegrees(imuTurnSum - wheelTurnSum)) > IMU_DISAGREE_DEG) {
                useImu = false;
                status = "IMU ignored: it disagrees with the wheels (check hub orientation)";
            } else {
                dTurn = dImu;
            }
        }

        // integrate at the middle of the turn (good enough at 50+ Hz)
        double mid = heading + dTurn / 2;
        double dx = dForward * Math.cos(mid) - dLeft * Math.sin(mid);
        double dy = dForward * Math.sin(mid) + dLeft * Math.cos(mid);
        x += dx;
        y += dy;
        heading = Pose2d.wrap(heading + dTurn);

        long n = System.nanoTime();
        if (lastNanos != 0) {
            double dt = (n - lastNanos) / 1e9;
            if (dt > 1e-4) {
                vx = dx / dt;
                vy = dy / dt;
                vh = dTurn / dt;
            }
        }
        lastNanos = n;
    }

    @Override
    public Pose2d getPose() { return new Pose2d(x, y, heading); }

    @Override
    public void setPose(Pose2d p) {
        x = p.x;
        y = p.y;
        heading = p.heading;
        readEncoders();
        if (useImu) lastImuYaw = imuYaw();
    }

    @Override
    public Pose2d getVelocity() { return new Pose2d(vx, vy, vh); }

    @Override
    public String status() { return status; }

    public boolean usingImu() { return useImu; }
}
