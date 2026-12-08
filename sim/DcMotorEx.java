package com.qualcomm.robotcore.hardware;

/** SIM STUB. getVelocity() is in encoder ticks per second, like the real one. */
public interface DcMotorEx extends DcMotor {
    double getVelocity();
    void setVelocity(double ticksPerSecond);
}
