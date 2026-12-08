package org.firstinspires.ftc.robotcore.external.navigation;

/** SIM STUB. */
public class Position {
    public DistanceUnit unit;
    public double x, y, z;
    public long acquisitionTime;
    public Position(DistanceUnit unit, double x, double y, double z, long acquisitionTime) {
        this.unit = unit; this.x = x; this.y = y; this.z = z; this.acquisitionTime = acquisitionTime;
    }
    public Position toUnit(DistanceUnit u) {
        return new Position(u, u.toUnit(x, unit), u.toUnit(y, unit), u.toUnit(z, unit), acquisitionTime);
    }
}
