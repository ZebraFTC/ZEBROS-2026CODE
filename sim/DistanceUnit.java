package org.firstinspires.ftc.robotcore.external.navigation;

/** SIM STUB. */
public enum DistanceUnit {
    METER(1.0), CM(0.01), MM(0.001), INCH(0.0254);
    public final double meters;
    DistanceUnit(double m) { meters = m; }
    public double toUnit(double value, DistanceUnit from) { return value * from.meters / meters; }
}
