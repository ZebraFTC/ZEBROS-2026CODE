package com.qualcomm.robotcore.eventloop.opmode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import zsim.SimWorld;

/** SIM STUB. Same method names as the real FTC LinearOpMode. Time and hardware come from SimWorld. */
public abstract class LinearOpMode {
    public HardwareMap hardwareMap;
    public Telemetry telemetry;
    public com.qualcomm.robotcore.hardware.Gamepad gamepad1 = new com.qualcomm.robotcore.hardware.Gamepad();
    public com.qualcomm.robotcore.hardware.Gamepad gamepad2 = new com.qualcomm.robotcore.hardware.Gamepad();

    public abstract void runOpMode() throws InterruptedException;

    public final boolean opModeIsActive() { return SimWorld.get().opModeIsActive(); }
    public final boolean opModeInInit() { return SimWorld.get().opModeInInit(); }
    public final boolean isStopRequested() { return SimWorld.get().isStopRequested(); }
    public final boolean isStarted() { return SimWorld.get().isStarted(); }
    public void waitForStart() { while (opModeInInit()) SimWorld.get().loopTick(); }
    private final double createdAt = zsim.SimClock.seconds();
    public double getRuntime() { return zsim.SimClock.seconds() - createdAt; }
    public final void idle() { SimWorld.get().loopTick(); }
    public final void sleep(long ms) {
        double end = zsim.SimClock.seconds() + ms / 1000.0;
        while (zsim.SimClock.seconds() < end && !isStopRequested()) SimWorld.get().loopTick();
    }
}
