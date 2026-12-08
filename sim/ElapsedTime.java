package com.qualcomm.robotcore.util;

import zsim.SimClock;

/** SIM STUB. Runs on simulated time. */
public class ElapsedTime {
    private long start = SimClock.nanoTime();
    public void reset() { start = SimClock.nanoTime(); }
    public long nanoseconds() { return SimClock.nanoTime() - start; }
    public double seconds() { return nanoseconds() / 1e9; }
    public double milliseconds() { return nanoseconds() / 1e6; }
    public double time() { return seconds(); }
}
