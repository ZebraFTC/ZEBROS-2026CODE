package com.qualcomm.hardware.gobilda;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

/** SIM STUB. The simulator subclasses this to report the true robot pose (sim.pinpointPresent=true). */
public class GoBildaPinpointDriver {
    public enum GoBildaOdometryPods { goBILDA_SWINGARM_POD, goBILDA_4_BAR_POD }
    public enum EncoderDirection { FORWARD, REVERSED }
    public enum DeviceStatus { NOT_READY, READY, CALIBRATING, FAULT_X_POD_NOT_DETECTED, FAULT_Y_POD_NOT_DETECTED, FAULT_NO_PODS_DETECTED, FAULT_IMU_RUNAWAY }
    public void setOffsets(double x, double y, DistanceUnit u) { }
    public void setEncoderResolution(GoBildaOdometryPods p) { }
    public void setEncoderDirections(EncoderDirection x, EncoderDirection y) { }
    public void resetPosAndIMU() { }
    public void update() { }
    public double getPosX(DistanceUnit u) { return 0; }
    public double getPosY(DistanceUnit u) { return 0; }
    public double getHeading(AngleUnit u) { return 0; }
    public double getVelX(DistanceUnit u) { return 0; }
    public double getVelY(DistanceUnit u) { return 0; }
    public double getHeadingVelocity(UnnormalizedAngleUnit u) { return 0; }
    public int getEncoderX() { return 0; }
    public int getEncoderY() { return 0; }
    public void setPosition(Pose2D p) { }
    public DeviceStatus getDeviceStatus() { return DeviceStatus.READY; }
}
