package com.qualcomm.robotcore.hardware;

import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

/** SIM STUB. */
public interface IMU {
    class Parameters {
        public final ImuOrientationOnRobot imuOrientationOnRobot;
        public Parameters(ImuOrientationOnRobot o) { this.imuOrientationOnRobot = o; }
    }
    boolean initialize(Parameters parameters);
    void resetYaw();
    YawPitchRollAngles getRobotYawPitchRollAngles();
}
