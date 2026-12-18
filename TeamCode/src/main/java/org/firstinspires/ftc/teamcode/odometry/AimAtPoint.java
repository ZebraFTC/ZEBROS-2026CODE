package org.firstinspires.ftc.teamcode.odometry;

/**
 * Computes angles in degrees from a robot pose to a target field point (x, y in inches).
 *
 * Field frame:
 *   - origin = center of the field
 *   - heading 0 = facing +x, counterclockwise is positive
 */
public class AimAtPoint {

    private final Pose2d currentPose;

    public AimAtPoint(Pose2d currentPose) {
        this.currentPose = currentPose;
    }

    /**
     * Returns the field angle in degrees from currentPose to (targetX, targetY).
     */
    public double angleToDeg(double targetX, double targetY) {
        double dx = targetX - currentPose.x;
        double dy = targetY - currentPose.y;
        return Math.toDegrees(Math.atan2(dy, dx));
    }

    /**
     * Returns the field angle in degrees from currentPose to another Pose2d's (x, y).
     */
    public double angleToDeg(Pose2d targetPose) {
        return angleToDeg(targetPose.x, targetPose.y);
    }

    /**
     * Returns the shortest signed turn in degrees in (-180, 180] needed for currentPose
     * to face (targetX, targetY). Positive = CCW (left), negative = CW (right).
     */
    public double turnAngleToDeg(double targetX, double targetY) {
        double desiredHeadingRad = Math.atan2(targetY - currentPose.y, targetX - currentPose.x);
        double deltaRad = Pose2d.wrap(desiredHeadingRad - currentPose.heading);
        return Math.toDegrees(deltaRad);
    }

    /**
     * Static helper when you don't want to instantiate AimAtPoint first.
     */
    public static double fromPoseToPointDeg(Pose2d robotPose, double targetX, double targetY) {
        return new AimAtPoint(robotPose).angleToDeg(targetX, targetY);
    }
}
