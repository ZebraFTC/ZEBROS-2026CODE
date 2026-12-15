package org.firstinspires.ftc.teamcode.odometry;

/**
 * Drive a mecanum robot to a field pose with simple P control. Gives back powers; the OpMode sets the motors.
 * Works with any Localizer. Not a path follower (no curves): good for short, straight moves.
 */
public class DriveToPose {
    public static double KP_IN = 0.07;          // power per inch of position error
    public static double KP_RAD = 1.0;          // turn power per radian of heading error
    public static double MAX_POWER = 0.55;
    public static double MAX_TURN = 0.4;
    public static double MIN_POWER = 0.15;      // below this the robot doesn't move
    public static double STRAFE_BOOST = 1.2;    // strafing is slower than driving, so push it a bit harder
    public static double POS_TOL_IN = 0.75;
    public static double HEADING_TOL_DEG = 1.5;
    public static double RAMP_SEC = 0.4;        // ease into full power so the wheels don't slip

    private double startSec = -1;

    /** Call before starting a new move. */
    public void reset() { startSec = -1; }

    /** {forward, strafeRight, turnClockwise} powers toward target. */
    public double[] powers(Pose2d cur, Pose2d target) {
        double now = System.nanoTime() / 1e9;
        if (startSec < 0) startSec = now;
        double ramp = RAMP_SEC <= 0 ? 1 : Math.min(1, 0.25 + (now - startSec) / RAMP_SEC);

        double dx = target.x - cur.x, dy = target.y - cur.y;
        double c = Math.cos(cur.heading), s = Math.sin(cur.heading);
        double errFwd = dx * c + dy * s;
        double errLeft = -dx * s + dy * c;
        double errH = Pose2d.wrap(target.heading - cur.heading);   // + = need to turn counterclockwise

        double f = KP_IN * errFwd, l = KP_IN * errLeft * STRAFE_BOOST;
        double mag = Math.hypot(f, l);
        double dist = Math.hypot(errFwd, errLeft);
        double max = MAX_POWER * ramp;
        if (mag > max) { f *= max / mag; l *= max / mag; }
        else if (dist > POS_TOL_IN && mag < MIN_POWER && mag > 1e-6) { f *= MIN_POWER / mag; l *= MIN_POWER / mag; }

        double turn = -KP_RAD * errH;   // clockwise power
        turn = Math.max(-MAX_TURN, Math.min(MAX_TURN, turn));
        if (Math.abs(Math.toDegrees(errH)) > HEADING_TOL_DEG && Math.abs(turn) < 0.08) turn = Math.signum(turn) * 0.08;
        return new double[]{f, -l, turn};
    }

    public boolean atTarget(Pose2d cur, Pose2d target) {
        return cur.distanceTo(target) <= POS_TOL_IN
                && Math.abs(Math.toDegrees(Pose2d.wrap(target.heading - cur.heading))) <= HEADING_TOL_DEG;
    }
}
