package com.qualcomm.hardware.limelightvision;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

/** SIM STUB. */
public class LLResultTypes {
    public static class FiducialResult {
        private final int id;
        private final double tx, ty;
        private final Pose3D camSpace;
        public FiducialResult(int id, double tx, double ty, Pose3D camSpace) { this.id = id; this.tx = tx; this.ty = ty; this.camSpace = camSpace; }
        public int getFiducialId() { return id; }
        public double getTargetXDegrees() { return tx; }
        public double getTargetYDegrees() { return ty; }
        public Pose3D getTargetPoseCameraSpace() { return camSpace; }
        public Pose3D getRobotPoseTargetSpace() { return null; }
    }
}
