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
}
