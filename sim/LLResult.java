package com.qualcomm.hardware.limelightvision;

import java.util.List;

/** SIM STUB. */
public class LLResult {
    private final boolean valid;
    private final long stalenessMs;
    private final long hubStampNanos;
    private final List<LLResultTypes.FiducialResult> fiducials;
    public LLResult(boolean valid, long stalenessMs, long hubStampNanos, List<LLResultTypes.FiducialResult> fiducials) {
        this.valid = valid; this.stalenessMs = stalenessMs; this.hubStampNanos = hubStampNanos; this.fiducials = fiducials;
    }
    public boolean isValid() { return valid; }
    public long getStaleness() { return stalenessMs; }
    public long getControlHubTimeStampNanos() { return hubStampNanos; }
    public List<LLResultTypes.FiducialResult> getFiducialResults() { return fiducials; }
    private org.firstinspires.ftc.robotcore.external.navigation.Pose3D botpose;
    private int botposeTags = 0;
    private double botposeAvgDist = 0;
    public void setBotpose(org.firstinspires.ftc.robotcore.external.navigation.Pose3D p, int tags, double avgDist) { botpose = p; botposeTags = tags; botposeAvgDist = avgDist; }
    public org.firstinspires.ftc.robotcore.external.navigation.Pose3D getBotpose_MT2() { return botpose; }
    public org.firstinspires.ftc.robotcore.external.navigation.Pose3D getBotpose() { return botpose; }
    public int getBotposeTagCount() { return botposeTags; }
    public double getBotposeAvgDist() { return botposeAvgDist; }
}
