package org.firstinspires.ftc.teamcode.odometry;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/**
 * SKELETON for when we add a goBILDA Pinpoint and 2 dead-wheel odometry pods. Not tested on a robot yet.
 *
 * Wiring/config: Pinpoint on an I2C port, named "pinpoint" in the robot config.
 * The Pinpoint does the math itself (it has its own IMU), so this class just reads it.
 *
 * SET THESE when the pods are on:
 *   X_POD_OFFSET_IN  how far LEFT of the robot center the forward-reading pod is (right = negative)
 *   Y_POD_OFFSET_IN  how far FORWARD of the robot center the sideways-reading pod is (back = negative)
 *   pod type and directions: push the robot forward, X must go up. Push it left, Y must go up.
 * Note: the Pinpoint's own frame is forward = +X, left = +Y. We rotate that into our field frame with setPose().
 */
public class PinpointLocalizer implements Localizer {
    public static double X_POD_OFFSET_IN = 0.0;   // PLACEHOLDER
    public static double Y_POD_OFFSET_IN = 0.0;   // PLACEHOLDER
    public static GoBildaPinpointDriver.GoBildaOdometryPods POD_TYPE =
            GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD;
    public static GoBildaPinpointDriver.EncoderDirection X_DIR = GoBildaPinpointDriver.EncoderDirection.FORWARD;
    public static GoBildaPinpointDriver.EncoderDirection Y_DIR = GoBildaPinpointDriver.EncoderDirection.FORWARD;

    private final GoBildaPinpointDriver pp;

    public PinpointLocalizer(GoBildaPinpointDriver pinpoint) {
        this.pp = pinpoint;
        pp.setOffsets(X_POD_OFFSET_IN, Y_POD_OFFSET_IN, DistanceUnit.INCH);
        pp.setEncoderResolution(POD_TYPE);
        pp.setEncoderDirections(X_DIR, Y_DIR);
        pp.resetPosAndIMU();   // robot must sit still for about half a second after this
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
        // Pinpoint velocity is already in its field frame. Heading rate left at 0 in this skeleton.
        return new Pose2d(pp.getVelX(DistanceUnit.INCH), pp.getVelY(DistanceUnit.INCH), 0);
    }

    @Override
    public String status() { return "pinpoint " + pp.getDeviceStatus(); }
}
