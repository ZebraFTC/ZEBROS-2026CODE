package org.firstinspires.ftc.teamcode.odometry;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

/**
 * goBILDA Pinpoint + 2 dead-wheel odometry pods. Not tested on the robot yet.
 *
 * Wiring/config: Pinpoint on Control Hub I2C port 1, named "pinpoint" in the robot config
 * (add it under I2C Bus 1 as "goBILDA Pinpoint Odometry Computer").
 * The Pinpoint does the math itself (it has its own IMU), so this class just reads it.
 *
 * SET THESE:
 *   FWD_POD_X_RIGHT_IN / SIDE_POD_Y_FWD_IN  where the pods are (team convention: x right, y forward)
 *   pod type and directions: push the robot forward, the X pod must count up. Push it left, the Y pod must go up.
 * Note: the Pinpoint's own frame is forward = +X, left = +Y. We rotate that into our field frame with setPose().
 */
public class PinpointLocalizer implements Localizer {
    // Pod positions from the robot's center, measured Dec 15 the team's way: x + = RIGHT, y + = FORWARD.
    // Both about 6 in (+/- 1/4 in).
    public static double FWD_POD_X_RIGHT_IN = 6.0;   // the pod that rolls when the robot drives FORWARD: how far right
    public static double SIDE_POD_Y_FWD_IN = 6.0;    // the pod that rolls when the robot STRAFES: how far forward
    // goBILDA's setOffsets() counts LEFT as + for the forward pod, so the code flips that one for you.
    // Check with the spin test in "Zebros Odometry Drive Test": spin in place a few turns, x/y should stay within
    // about 1 in. If they trace a circle, a sign is off (try flipping one of the two numbers above).
    public static GoBildaPinpointDriver.GoBildaOdometryPods POD_TYPE =
            GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD;
    public static GoBildaPinpointDriver.EncoderDirection X_DIR = GoBildaPinpointDriver.EncoderDirection.FORWARD;
    public static GoBildaPinpointDriver.EncoderDirection Y_DIR = GoBildaPinpointDriver.EncoderDirection.FORWARD;

    private final GoBildaPinpointDriver pp;

    public PinpointLocalizer(GoBildaPinpointDriver pinpoint) {
        this.pp = pinpoint;
        pp.setOffsets(-FWD_POD_X_RIGHT_IN, SIDE_POD_Y_FWD_IN, DistanceUnit.INCH);
        pp.setEncoderResolution(POD_TYPE);
        pp.setEncoderDirections(X_DIR, Y_DIR);
        pp.resetPosAndIMU();   // robot must sit still for about a quarter second after this
    }

    @Override
    public void update() { pp.update(); }

    @Override
    public Pose2d getPose() {
        return new Pose2d(pp.getPosX(DistanceUnit.INCH), pp.getPosY(DistanceUnit.INCH), pp.getHeading(AngleUnit.RADIANS));
    }

    @Override
    public void setPose(Pose2d p) {
        pp.setPosition(new Pose2D(DistanceUnit.INCH, p.x, p.y, AngleUnit.RADIANS, p.heading));
    }

    @Override
    public Pose2d getVelocity() {
        return new Pose2d(pp.getVelX(DistanceUnit.INCH), pp.getVelY(DistanceUnit.INCH),
                pp.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS));
    }

    @Override
    public String status() { return "pinpoint " + pp.getDeviceStatus(); }

    /** Raw pod counts, for checking directions: push forward = X goes up, push left = Y goes up. */
    public String rawPods() { return "X pod " + pp.getEncoderX() + " | Y pod " + pp.getEncoderY(); }
}
