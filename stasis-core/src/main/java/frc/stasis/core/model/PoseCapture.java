package frc.stasis.core.model;

import org.wpilib.math.geometry.Pose3d;

/**
 * Snapshot travado (LOCKED) de uma câmera em uma posição específica do gabarito.
 */
public record PoseCapture(
    DockPoseSpec dockPose,
    Pose3d robotPoseInWorld,
    Pose3d meanCameraPoseInWorld,
    double positionStdMeters,
    double rotationStdRadians,
    int samplesUsed,
    VisionSourceMode sourceMode) {}