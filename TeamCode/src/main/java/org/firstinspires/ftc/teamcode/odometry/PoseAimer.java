package org.firstinspires.ftc.teamcode.odometry;

/**
 * Aiming from odometry: given where the robot is, where should the turret (or the robot) point, and how fast
 * should the flywheel spin? No camera needed, so it keeps working when the tag is blocked.
 *
 *   turret angle = wrap( atan2(goalY - turretY, goalX - turretX) - robotHeading )
 *
 * Turret angles here are degrees, POSITIVE = RIGHT (clockwise), 0 = straight ahead. That's the same as the
 * autos' turret code (multiply by TURRET_SIGN there if the motor is backwards).
 */
public class PoseAimer {
    // Turret pivot position on the robot, from the robot's center. PLACEHOLDER (measure it).
    public static double TURRET_FWD_IN = 0.0;
    public static double TURRET_LEFT_IN = 0.0;
    // Software limits, 5 deg inside the +/-65 deg hard stops.
    public static double TURRET_MIN_DEG = -60.0, TURRET_MAX_DEG = 60.0;
    // Distance (in) -> flywheel RPM. PLACEHOLDER: only the 2300 RPM row is from the real robot (TeleOp preset).
    // Fill this in by shooting from a few distances and writing down what goes in.
    public static double[][] RPM_TABLE = {
            {30, 2100},
            {43, 2300},
            {60, 2550},
            {80, 2850},
    };
    // Shooting while moving: aim where the robot will be this many seconds from now. 0 = off (stand still).
    public static double LEAD_SEC = 0.0;

    public static class Solution {
        public double distanceIn;      // turret pivot to goal
        public double fieldBearingRad; // direction from the turret to the goal, field frame
        public double turretDeg;       // what the turret should point at (+ = right), clamped to the limits
        public boolean turretCanReach; // false = turn the robot too
        public double robotHeadingRad; // which way the ROBOT should face if the turret stays at 0
        public double rpm;

        @Override
        public String toString() {
            return String.format("dist %.1f in | turret %.1f deg%s | face %.1f deg | %.0f rpm", distanceIn, turretDeg,
                    turretCanReach ? "" : " (OUT OF RANGE)", Math.toDegrees(robotHeadingRad), rpm);
        }
    }

    public static Solution solve(Pose2d robot, Pose2d velocity, double goalX, double goalY) {
        Pose2d r = robot;
        if (LEAD_SEC > 0 && velocity != null) {
            r = new Pose2d(robot.x + velocity.x * LEAD_SEC, robot.y + velocity.y * LEAD_SEC,
                    robot.heading + velocity.heading * LEAD_SEC);
        }
        double c = Math.cos(r.heading), s = Math.sin(r.heading);
        double tx = r.x + TURRET_FWD_IN * c - TURRET_LEFT_IN * s;
        double ty = r.y + TURRET_FWD_IN * s + TURRET_LEFT_IN * c;

        Solution out = new Solution();
        out.fieldBearingRad = Math.atan2(goalY - ty, goalX - tx);
        out.distanceIn = Math.hypot(goalX - tx, goalY - ty);
        double relLeft = Pose2d.wrap(out.fieldBearingRad - r.heading);   // + = goal is to our left
        double want = -Math.toDegrees(relLeft);                         // + = right
        out.turretCanReach = want >= TURRET_MIN_DEG && want <= TURRET_MAX_DEG;
        out.turretDeg = Math.max(TURRET_MIN_DEG, Math.min(TURRET_MAX_DEG, want));
        out.robotHeadingRad = out.fieldBearingRad;
        out.rpm = rpmFor(out.distanceIn);
        return out;
    }

    /** Straight-line interpolation in RPM_TABLE (clamped at the ends). */
    public static double rpmFor(double distIn) {
        double[][] t = RPM_TABLE;
        if (distIn <= t[0][0]) return t[0][1];
        for (int i = 1; i < t.length; i++) {
            if (distIn <= t[i][0]) {
                double f = (distIn - t[i - 1][0]) / (t[i][0] - t[i - 1][0]);
                return t[i - 1][1] + f * (t[i][1] - t[i - 1][1]);
            }
        }
        return t[t.length - 1][1];
    }
}
