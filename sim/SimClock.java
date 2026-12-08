package zsim;

/** Simulated time. The auto's System.nanoTime() calls are pointed here in the sim copy only. */
public final class SimClock {
    private static long nanos = 1_000_000_000L;
    private SimClock() { }
    public static long nanoTime() { return nanos; }
    public static double seconds() { return nanos / 1e9; }
    static void reset() { nanos = 1_000_000_000L; }
    static void advance(double sec) { nanos += Math.round(sec * 1e9); }
}
