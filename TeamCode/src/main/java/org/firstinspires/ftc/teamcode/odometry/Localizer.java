package org.firstinspires.ftc.teamcode.odometry;

/**
 * Anything that can tell us where the robot is. Swap the hardware without touching the autos:
 *   - MecanumEncoderLocalizer: the 4 drive wheel encoders + Control Hub IMU (works NOW, drifts a bit)
 *   - PinpointLocalizer: goBILDA Pinpoint + 2 dead-wheel pods (best, needs the hardware)
 *   - FusedLocalizer: wraps one of the above and nudges it with Limelight MegaTag2 readings
 *
 * Call update() exactly once per loop, then read getPose().
 */
public interface Localizer {
    void update();

    Pose2d getPose();

    void setPose(Pose2d pose);

    /** Field-frame velocity: x, y in inches/s, heading in rad/s. */
    Pose2d getVelocity();

    /** Short status for telemetry ("ok", "IMU ignored: disagrees with wheels", ...). */
    String status();
}
