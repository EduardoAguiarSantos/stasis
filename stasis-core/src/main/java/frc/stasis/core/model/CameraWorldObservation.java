package frc.stasis.core.model;

import org.wpilib.math.geometry.Pose3d;

/**
 * Observação instantânea unificada da pose da câmera no referencial do mundo (^W T_C).
 * Tanto o leitor MegaTag1 quanto o fallback de Raw Tags emitem este mesmo record.
 */
public record CameraWorldObservation(
    CameraSlot camera,
    double timestampSeconds,
    Pose3d cameraPoseInWorld,
    int tagCount,
    double maxAmbiguity,
    double avgTagDistanceMeters,
    VisionSourceMode sourceMode) {

  public boolean hasValidTags(int minTags, double maxAllowedAmbiguity) {
    return tagCount >= minTags && maxAmbiguity <= maxAllowedAmbiguity;
  }
}