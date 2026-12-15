package org.firstinspires.ftc.teamcode.odometry;

/**
 * Wheel (or pod) odometry, nudged toward the Limelight's position whenever it has a good reading.
 * Simple and safe: each good camera reading removes VISION_GAIN of the x/y error. Heading stays from the
 * wheels/IMU. Readings that jump too far, or come while we're moving fast, are thrown out.
 *
 * With LimelightPose.ENABLED = false this is exactly the base localizer.
 */
public class FusedLocalizer implements Localizer {
    public static double VISION_GAIN = 0.3;
    public static double MAX_JUMP_IN = 12.0;
    public static double MAX_SPEED_IPS = 20.0;
    public static double MAX_TURN_DPS = 60.0;

    private final Localizer base;
    private final LimelightPose vision;
    private int accepted = 0, rejected = 0;
    private String last = "-";

    public FusedLocalizer(Localizer base, LimelightPose vision) {
        this.base = base;
        this.vision = vision;
    }

    @Override
    public void update() {
        base.update();
        if (vision == null) return;
        Pose2d odo = base.getPose();
        Pose2d cam = vision.read(odo.heading);
        if (cam == null) { last = vision.status(); return; }
        Pose2d v = base.getVelocity();
        double speed = Math.hypot(v.x, v.y), turn = Math.toDegrees(Math.abs(v.heading));
        double jump = odo.distanceTo(cam);
        if (jump > MAX_JUMP_IN || speed > MAX_SPEED_IPS || turn > MAX_TURN_DPS) {
            rejected++;
            last = String.format("rejected (jump %.1f in, %.0f in/s, %.0f deg/s)", jump, speed, turn);
            return;
        }
        accepted++;
        last = String.format("used (moved %.1f in)", jump * VISION_GAIN);
        base.setPose(new Pose2d(odo.x + (cam.x - odo.x) * VISION_GAIN, odo.y + (cam.y - odo.y) * VISION_GAIN, odo.heading));
    }

    @Override public Pose2d getPose() { return base.getPose(); }
    @Override public void setPose(Pose2d p) { base.setPose(p); }
    @Override public Pose2d getVelocity() { return base.getVelocity(); }

    @Override
    public String status() {
        return base.status() + " | camera: " + last + " (" + accepted + " used, " + rejected + " rejected)";
    }
}
