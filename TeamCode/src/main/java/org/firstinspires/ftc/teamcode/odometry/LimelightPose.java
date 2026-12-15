package org.firstinspires.ftc.teamcode.odometry;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

/**
 * SKELETON: robot position from the Limelight (MegaTag2), to correct wheel odometry drift.
 *
 * BEFORE THIS CAN BE TURNED ON:
 *   1. Upload a field map (.fmap) with our season's tag positions to the Limelight, and use a pipeline
 *      with "Full 3D" / MegaTag on. Set the camera's position on the robot in the Limelight web UI.
 *   2. Our HIVE tags sit on CELLs that MOVE when the HIVE tips. A moving tag in a static field map gives a wrong
 *      position. Only list tags in TRUSTED_TAG_IDS that never move, or that we know haven't moved yet.
 *   3. Find how the Limelight's field frame lines up with ours (see Pose2d for ours) and set LL_ROT_DEG / offsets.
 * Until then ENABLED = false and read() always returns null.
 */
public class LimelightPose {
    public static boolean ENABLED = false;
    public static int[] TRUSTED_TAG_IDS = {};       // tags that are safe to localize from (none yet)
    public static long MAX_STALENESS_MS = 100;
    public static double MAX_AVG_TAG_DIST_M = 3.0;  // far tags give noisy poses
    // Limelight field frame -> our field frame: rotate by LL_ROT_DEG, then shift.
    public static double LL_ROT_DEG = 0.0;          // PLACEHOLDER
    public static double LL_X_OFFSET_IN = 0.0;      // PLACEHOLDER
    public static double LL_Y_OFFSET_IN = 0.0;      // PLACEHOLDER

    private final Limelight3A ll;
    private long lastStamp = 0;
    private String status = "off";

    public LimelightPose(Limelight3A limelight) {
        this.ll = limelight;
    }

    /**
     * Returns a NEW field pose from the camera, or null if there's no fresh, trustworthy reading.
     * headingRad = our current heading estimate (MegaTag2 needs it).
     */
    public Pose2d read(double headingRad) {
        if (!ENABLED || ll == null) {
            status = ENABLED ? "no limelight" : "off (LimelightPose.ENABLED = false)";
            return null;
        }
        double rot = Math.toRadians(LL_ROT_DEG);
        ll.updateRobotOrientation(Math.toDegrees(Pose2d.wrap(headingRad - rot)));
        LLResult r = ll.getLatestResult();
        if (r == null || !r.isValid()) { status = "no result"; return null; }
        if (r.getStaleness() > MAX_STALENESS_MS) { status = "stale"; return null; }
        long stamp = r.getControlHubTimeStampNanos();
        if (stamp == lastStamp) { status = "same frame"; return null; }
        lastStamp = stamp;
        if (r.getFiducialResults().isEmpty()) { status = "no tags"; return null; }
        for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
            if (!trusted(f.getFiducialId())) { status = "saw untrusted tag " + f.getFiducialId(); return null; }
        }
        if (r.getBotposeAvgDist() > MAX_AVG_TAG_DIST_M) { status = "tags too far"; return null; }
        Pose3D p = r.getBotpose_MT2();
        if (p == null || p.getPosition() == null) { status = "no MT2 pose"; return null; }

        double lx = p.getPosition().x / 0.0254, ly = p.getPosition().y / 0.0254;   // meters -> inches
        double fx = lx * Math.cos(rot) - ly * Math.sin(rot) + LL_X_OFFSET_IN;
        double fy = lx * Math.sin(rot) + ly * Math.cos(rot) + LL_Y_OFFSET_IN;
        status = "ok (" + r.getFiducialResults().size() + " tags)";
        return new Pose2d(fx, fy, headingRad);   // MegaTag2 takes heading from us, so keep ours
    }

    private static boolean trusted(int id) {
        for (int t : TRUSTED_TAG_IDS) if (t == id) return true;
        return false;
    }

    public String status() { return status; }
}
