package org.firstinspires.ftc.teamcode.Mechanisms;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Flywheel + intake/transfer + flap, for the autos. NOT used by any TeleOp.
 *
 * Same motor names, directions and ADRC numbers as EncoderDriveTrain, so it behaves like TeleOp.
 *
 * Shooting is one ball at a time:
 *   1. wait until the flywheel is at speed (and stays there for speedHoldSec)
 *   2. open the flap and feed until the flywheel speed dips (that's a ball going out) or pulseMaxSec runs out
 *   3. stop feeding (and close the flap if closeFlapBetweenShots) and let the flywheel recover
 *   4. repeat until we've counted enough shots, or run out of time
 *
 * Call update() every loop. It never blocks.
 */
public class ShooterFeeder {

    // ---------- settings (the autos set these) ----------
    public double rpm = 2300;               // gamepad2 dpad right preset in TeleOp
    public boolean useAdrc = true;          // false = plain fixed power (what AutoRed does)
    public double fixedPower = 0.5;         // only if useAdrc is false
    public double flapShoot = 0.0;          // TeleOp: gamepad2 A = 0 = "Flap Open"
    public double flapHold = 0.3;           // TeleOp: gamepad2 B = 0.3 = "Flap Closed"
    public double feedPower = 1.0;          // right trigger in TeleOp
    public double spinupTol = 0.05;         // "at speed" = within 5%
    public double speedHoldSec = 0.0;       // must stay at speed this long before each ball
    public double spinupTimeoutSec = 2.0;   // never got to speed? feed anyway after this (first ball only)
    public double dipFrac = 0.06;           // speed drops more than this below target = a ball went out
    public double softDipFrac = 0.02;       // a pulse that ends with a smaller drop than dipFrac but at least this
                                            // still counts as a ball (the real dip may be smaller than in the sim)
    public double pulseMaxSec = 0.5;        // feed at most this long waiting for a dip
    public int pulseRetries = 2;            // pulses in a row with no dip before we give up
    public double recoverMaxSec = 0.8;      // wait at most this long for the flywheel to come back
    public boolean abortIfNoRecover = false;// true = stop shooting if it never recovers
    public boolean closeFlapBetweenShots = false;
    // If NO ball comes out at all, try the flap the other way once (in case flapShoot/flapHold are swapped).
    public boolean autoSwapFlap = true;
    public double flapMoveSec = 0.15;       // time for the flap servo to move

    public enum State { OFF, SPINNING, WAIT_SPEED, FLAP_OPENING, FEEDING, RECOVERING, DONE }

    private final DcMotorEx shooter;
    private final DcMotor intake, transfer;
    private final Servo flap;
    private final ADRC_driver adrc;

    private boolean on = false;
    private long lastNanos = 0;
    private State state = State.OFF;
    private int shotsWanted = 0, shotsSeen = 0, pulses = 0, pulsesNoDip = 0;
    private double stateStart = 0, shootStart = 0, shootMaxSec = 6, atSpeedSince = -1;
    private boolean firstBall = true;
    private boolean flapSwapped = false;
    private double lastPower = 0;
    private String why = "";

    public ShooterFeeder(HardwareMap hw, double adrcB0, double adrcOmegaO, double adrcOmegaC) {
        intake = hw.get(DcMotor.class, "Intake");
        transfer = hw.get(DcMotor.class, "Transfer");
        shooter = hw.get(DcMotorEx.class, "Shooter");
        flap = hw.get(Servo.class, "Flap");
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        adrc = new ADRC_driver(adrcB0, adrcOmegaO, adrcOmegaC);
    }

    /** Close the flap so preloads can't roll into the flywheel. Call in INIT. */
    public void holdBalls() {
        flap.setPosition(flapHold);
        setFeed(0);
    }

    public void setOn(boolean on) {
        if (on && !this.on) {
            adrc.reset(shooter.getVelocity());
            lastNanos = System.nanoTime();
        }
        this.on = on;
        if (state == State.OFF && on) state = State.SPINNING;
        if (!on) state = State.OFF;
    }

    public double targetTicksPerSec() { return rpm / 60.0 * 28.0; }   // same conversion as EncoderDriveTrain
    public double velocity() { return shooter.getVelocity(); }
    public boolean near(double tol) {
        double t = targetTicksPerSec();
        return Math.abs(velocity() - t) <= t * tol;
    }
    public State state() { return state; }
    public int shotsSeen() { return shotsSeen; }
    /** Shots counted from a small dip. If this is most of them, lower dipFrac (DIP_FRAC in the auto). */
    public int softShots() { return softShots; }
    public int pulses() { return pulses; }
    public String why() { return why; }
    /** True if we had to swap the flap numbers to get a ball out. Fix FLAP_SHOOT / FLAP_HOLD in the code if so. */
    public boolean flapSwapped() { return flapSwapped && shotsSeen > 0; }
    public double power() { return lastPower; }
    /** True while a ball might be going through (don't move the robot or the turret now). */
    public boolean busyFeeding() { return state == State.FEEDING || state == State.FLAP_OPENING; }

    /** Start shooting n balls. Give up after maxSec. */
    public void startShots(int n, double maxSec) {
        setOn(true);
        shotsWanted = n;
        shotsSeen = 0;
        softShots = 0;
        pulses = 0;
        pulsesNoDip = 0;
        shootMaxSec = maxSec;
        shootStart = now();
        firstBall = true;
        atSpeedSince = -1;
        go(State.WAIT_SPEED);
        why = "";
    }

    /** Stop shooting now: feed off, flap closed. The flywheel keeps spinning if it's on. */
    public void stopShots(String reason) {
        setFeed(0);
        flap.setPosition(flapHold);
        if (state != State.OFF) state = on ? State.DONE : State.OFF;
        if (why.isEmpty()) why = reason;
    }

    /**
     * Call every loop. aimOk = false pauses before the next ball (a ball already going keeps going).
     */
    public void update(boolean aimOk) {
        // --- flywheel control
        long n = System.nanoTime();
        double dt = lastNanos == 0 ? 0.02 : (n - lastNanos) / 1e9;
        lastNanos = n;
        double vel = shooter.getVelocity();
        if (on) {
            lastPower = useAdrc ? adrc.calculate(targetTicksPerSec(), vel, dt) : fixedPower;
        } else {
            lastPower = 0;
            adrc.reset(vel);
        }
        shooter.setPower(lastPower);

        // --- shot sequence
        if (state == State.OFF || state == State.SPINNING || state == State.DONE) return;
        double t = now();
        if (t - shootStart > shootMaxSec) {
            stopShots("out of time");
            return;
        }
        double target = targetTicksPerSec();
        switch (state) {
            case WAIT_SPEED: {
                setFeed(0);
                boolean ok = near(spinupTol);
                if (ok && atSpeedSince < 0) atSpeedSince = t;
                if (!ok) atSpeedSince = -1;
                boolean held = ok && t - atSpeedSince >= speedHoldSec;
                boolean gaveUp = firstBall && t - stateStart > spinupTimeoutSec;   // never got there: shoot anyway
                if ((held || gaveUp) && aimOk) {
                    flap.setPosition(flapShoot);
                    go(closeFlapBetweenShots || firstBall ? State.FLAP_OPENING : State.FEEDING);
                }
                break;
            }
            case FLAP_OPENING:
                setFeed(0);
                flap.setPosition(flapShoot);
                if (t - stateStart >= flapMoveSec) go(State.FEEDING);
                break;
            case FEEDING: {
                if (stateTimeIsZero()) {
                    pulses++;
                    pulseStartVel = vel;
                    pulseMinVel = vel;
                }
                pulseMinVel = Math.min(pulseMinVel, vel);
                setFeed(feedPower);
                // a dip from where this pulse started (or from the target, whichever is lower)
                boolean dipped = vel < Math.min(target, pulseStartVel) * (1 - dipFrac);
                if (dipped) {
                    shotsSeen++;
                    pulsesNoDip = 0;
                    endPulse();
                } else if (t - stateStart >= pulseMaxSec) {
                    double drop = (pulseStartVel - pulseMinVel) / Math.max(1, pulseStartVel);
                    if (drop >= softDipFrac) {   // something hit the flywheel, just less than dipFrac
                        shotsSeen++;
                        softShots++;
                        pulsesNoDip = 0;
                    } else {
                        pulsesNoDip++;
                    }
                    endPulse();
                }
                break;
            }
            case RECOVERING:
                setFeed(0);
                if (shotsSeen >= shotsWanted) {
                    stopShots("all shots out");
                } else if (pulsesNoDip > pulseRetries && shotsSeen == 0 && autoSwapFlap && !flapSwapped) {
                    double t2 = flapShoot;   // nothing came out: maybe the flap numbers are backwards
                    flapShoot = flapHold;
                    flapHold = t2;
                    flapSwapped = true;
                    pulsesNoDip = 0;
                    firstBall = true;
                    atSpeedSince = -1;
                    flap.setPosition(flapHold);
                    go(State.WAIT_SPEED);
                } else if (pulsesNoDip > pulseRetries) {
                    stopShots(shotsSeen == 0 && flapSwapped ? "no ball came out with either flap position (empty or jammed?)"
                            : "no ball came out (empty or jammed)");
                } else if (near(spinupTol)) {
                    atSpeedSince = -1;
                    go(State.WAIT_SPEED);
                } else if (t - stateStart >= recoverMaxSec) {
                    if (abortIfNoRecover) stopShots("flywheel never recovered");
                    else { atSpeedSince = -1; go(State.WAIT_SPEED); }
                }
                break;
            default:
                break;
        }
    }

    private boolean pulseCounted = false;
    private double pulseStartVel = 0, pulseMinVel = 0;
    private int softShots = 0;
    private boolean stateTimeIsZero() {
        if (!pulseCounted) { pulseCounted = true; return true; }
        return false;
    }

    private void endPulse() {
        setFeed(0);
        firstBall = false;
        if (closeFlapBetweenShots) flap.setPosition(flapHold);
        go(State.RECOVERING);
    }

    private void go(State s) {
        state = s;
        stateStart = now();
        pulseCounted = false;
    }

    public void setFeed(double p) {
        intake.setPower(p);
        transfer.setPower(p);
    }

    public void allOff() {
        setOn(false);
        setFeed(0);
        flap.setPosition(flapHold);
        shooter.setPower(0);
    }

    private static double now() { return System.nanoTime() / 1e9; }
}
