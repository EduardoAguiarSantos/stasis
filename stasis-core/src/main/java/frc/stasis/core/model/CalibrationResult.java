package frc.stasis.core.model;

import java.util.List;
import org.wpilib.math.geometry.Transform3d;

/**
 * Resultado final consolidado e auditável da calibração de uma câmera.
 */
public record CalibrationResult(
    CameraSlot camera,
    Transform3d robotToCamera,
    double[] limelightPoseSet,
    int posesUsed,
    double maxInterPosePosResidualMeters,
    double maxInterPoseRotResidualDegrees,
    double cadPosDeltaMeters,
    double cadRotDeltaDegrees,
    List<String> blockingErrors,
    boolean approved) {}