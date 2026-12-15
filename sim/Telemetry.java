package org.firstinspires.ftc.robotcore.external;

/** SIM STUB. */
public interface Telemetry {
    Object addData(String caption, Object value);
    Object addData(String caption, String format, Object... args);
    boolean update();
    default Object addLine(String line) { return null; }
}
