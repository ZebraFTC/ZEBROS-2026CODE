package org.firstinspires.ftc.robotcore.external.navigation;

/** SIM STUB. */
public enum AngleUnit {
    DEGREES, RADIANS;
    public static double normalizeDegrees(double deg) {
        while (deg >= 180.0) deg -= 360.0;
        while (deg < -180.0) deg += 360.0;
        return deg;
    }
    public static double normalizeRadians(double rad) {
        while (rad >= Math.PI) rad -= 2 * Math.PI;
        while (rad < -Math.PI) rad += 2 * Math.PI;
        return rad;
    }
}
