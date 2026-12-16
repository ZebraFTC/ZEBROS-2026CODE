package org.firstinspires.ftc.robotcore.external.navigation;

/** SIM STUB. */
public class Pose2D {
    protected final double x, y, heading;
    protected final DistanceUnit distanceUnit;
    protected final AngleUnit headingUnit;
    public Pose2D(DistanceUnit du, double x, double y, AngleUnit au, double heading) {
        this.distanceUnit = du; this.x = x; this.y = y; this.headingUnit = au; this.heading = heading;
    }
    public double getX(DistanceUnit u) { return u.toUnit(x, distanceUnit); }
    public double getY(DistanceUnit u) { return u.toUnit(y, distanceUnit); }
    public double getHeading(AngleUnit u) {
        double rad = headingUnit == AngleUnit.RADIANS ? heading : Math.toRadians(heading);
        return u == AngleUnit.RADIANS ? rad : Math.toDegrees(rad);
    }
}
