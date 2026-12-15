package org.firstinspires.ftc.teamcode.Mechanisms;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

/**
 * Finds our HIVE CELL in the Limelight picture. Used by the odometry auto (the V4 auto has its own copy of the
 * same logic). Not used by any TeleOp.
 *
 * Picks the one of our tags closest to the middle of the picture, then averages tx over every visible tag on
 * that CELL's 4-tag sticker, so we aim at the CELL's middle instead of one corner tag.
 * Call update() once per loop.
 */
public class HiveTagCamera {
    public int[] redIds = {30, 31, 32, 33, 34, 35, 36, 37};
    public int[] blueIds = {38, 39, 40, 41, 42, 43, 44, 45};
    public int[] practiceIds = {1, 2, 3};
    public boolean acceptPractice = true;
    public long maxAgeMs = 250;

    private final Limelight3A ll;
    private final boolean red;
    private boolean visible = false, newFrame = false;
    private int id = -1, frames = 0, inCell = 0;
    private double tx = 0;
    private long lastStamp = 0;

    public HiveTagCamera(Limelight3A limelight, boolean red) {
        this.ll = limelight;
        this.red = red;
    }

    public boolean present() { return ll != null; }
    public boolean visible() { return visible; }
    public boolean newFrame() { return newFrame; }
    public int frames() { return frames; }
    public double tx() { return tx; }
    public int id() { return id; }

    public void update() {
        boolean seen = false;
        newFrame = false;
        if (ll != null) {
            LLResult r = ll.getLatestResult();
            if (r != null && r.isValid() && r.getStaleness() <= maxAgeMs) {
                long s = r.getControlHubTimeStampNanos();
                newFrame = s != lastStamp;
                lastStamp = s;
                double best = 1e9;
                for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
                    if (!ours(f.getFiducialId())) continue;
                    double a = Math.abs(f.getTargetXDegrees());
                    if (a < best) { best = a; id = f.getFiducialId(); seen = true; }
                }
                if (seen) {
                    boolean cell = id >= 30 && id <= 45;
                    int c = (id - 30) / 4;
                    double sum = 0;
                    int n = 0;
                    for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
                        int i = f.getFiducialId();
                        if (cell ? (i >= 30 && i <= 45 && (i - 30) / 4 == c) : i == id) {
                            sum += f.getTargetXDegrees();
                            n++;
                        }
                    }
                    tx = sum / n;
                    inCell = n;
                }
            }
        }
        visible = seen;
        if (!seen) frames = 0;
        else if (newFrame) frames++;
    }

    private boolean ours(int i) {
        if (acceptPractice) for (int p : practiceIds) if (p == i) return true;
        for (int a : red ? redIds : blueIds) if (a == i) return true;
        return false;
    }

    @Override
    public String toString() {
        return visible ? String.format("ID %d (%d on sticker) tx %.1f, %d frames", id, inCell, tx, frames) : "none of ours";
    }
}
