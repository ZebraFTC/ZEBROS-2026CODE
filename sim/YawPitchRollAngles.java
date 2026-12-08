package org.firstinspires.ftc.robotcore.external.navigation;

/** SIM STUB. Stored in degrees. */
public class YawPitchRollAngles {
    private final double yawDeg, pitchDeg, rollDeg;
    public YawPitchRollAngles(double yawDeg, double pitchDeg, double rollDeg) { this.yawDeg = yawDeg; this.pitchDeg = pitchDeg; this.rollDeg = rollDeg; }
    public double getYaw(AngleUnit u) { return u == AngleUnit.DEGREES ? yawDeg : Math.toRadians(yawDeg); }
    public double getPitch(AngleUnit u) { return u == AngleUnit.DEGREES ? pitchDeg : Math.toRadians(pitchDeg); }
    public double getRoll(AngleUnit u) { return u == AngleUnit.DEGREES ? rollDeg : Math.toRadians(rollDeg); }
}
