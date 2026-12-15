package org.firstinspires.ftc.teamcode.odometry;

/**
 * Where things are on the field, in OUR field frame (see Pose2d). Written for RED; BLUE is mirrored.
 *
 * EVERY NUMBER HERE IS A PLACEHOLDER. They match the guessed field in /sim (HIVE spots from the game manual,
 * start spot made up), so the simulator can run the odometry auto. Measure the real field and fix them:
 *   - GOAL: the middle of the CELL opening we shoot into (the one facing up at the start of the match)
 *   - START: where we put the robot before the match (its center), and which way it faces
 *   - SHOOT: where we want to stop and shoot from
 *   - PARK: where we end up
 */
public class FieldConstants {
    // The CELL we shoot at (RED). Its AprilTags are 30-33 / 34-37; ours faces up at the start in the sim.
    public static double GOAL_X = -10.0, GOAL_Y = -9.4;   // inches, PLACEHOLDER
    public static double GOAL_HEIGHT_IN = 38.0;           // PLACEHOLDER, not used yet

    // RED poses (x in, y in, heading deg). Same start spot the sim uses for the simple auto.
    public static double[] START = {-52.0, 10.0, -12.8};
    public static double[] SHOOT = {-51.8, 0.1, -12.8};
    public static double[] PARK = {-52.0, 24.0, 0.0};

    public static Pose2d start(boolean red) { return pick(START, red); }
    public static Pose2d shoot(boolean red) { return pick(SHOOT, red); }
    public static Pose2d park(boolean red) { return pick(PARK, red); }

    public static double goalX(boolean red) { return red ? GOAL_X : -GOAL_X; }
    public static double goalY(boolean red) { return GOAL_Y; }

    private static Pose2d pick(double[] p, boolean red) {
        Pose2d r = Pose2d.deg(p[0], p[1], p[2]);
        return red ? r : r.mirrorForBlue();
    }
}
