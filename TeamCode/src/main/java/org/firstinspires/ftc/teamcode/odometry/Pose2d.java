package org.firstinspires.ftc.teamcode.odometry;

/**
 * A robot position on the field: x, y in inches, heading in radians.
 *
 * OUR FIELD FRAME (used by everything in this package, and by the simulator in /sim):
 *   - origin = center of the field
 *   - RED alliance half is x < 0, BLUE half is x > 0, audience wall is y = -72
 *   - heading 0 = facing +x, counterclockwise is positive
 * The Limelight's field frame may be different. LimelightPose converts it (see its settings).
 */
public class Pose2d {
    public final double x, y, heading;

    public Pose2d(double x, double y, double heading) {
        this.x = x;
        this.y = y;
        this.heading = heading;
    }

    public static Pose2d deg(double x, double y, double headingDeg) {
        return new Pose2d(x, y, Math.toRadians(headingDeg));
    }

    public double headingDeg() { return Math.toDegrees(heading); }

    public double distanceTo(Pose2d o) { return Math.hypot(o.x - x, o.y - y); }

    /** Move by (forward, left) in the ROBOT's frame, then turn by dHeading. */
    public Pose2d plusRobot(double forward, double left, double dHeading) {
        double c = Math.cos(heading), s = Math.sin(heading);
        return new Pose2d(x + forward * c - left * s, y + forward * s + left * c, wrap(heading + dHeading));
    }

    /** RED pose -> the matching BLUE pose (mirror across the center line x = 0). */
    public Pose2d mirrorForBlue() {
        return new Pose2d(-x, y, wrap(Math.PI - heading));
    }

    public Pose2d withHeading(double h) { return new Pose2d(x, y, wrap(h)); }

    /** Angle in (-pi, pi]. */
    public static double wrap(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a <= -Math.PI) a += 2 * Math.PI;
        return a;
    }

    @Override
    public String toString() {
        return String.format("(%.1f, %.1f) in, %.1f deg", x, y, headingDeg());
    }
}
