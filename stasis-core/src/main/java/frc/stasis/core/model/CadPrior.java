package frc.stasis.core.model;

import org.wpilib.math.geometry.Transform3d;

/**
 * Pose nominal vinda do CAD e tolerâncias máximas aceitáveis para a trava 8B.
 */
public record CadPrior(
    Transform3d nominalRobotToCamera,
    double maxPositionDeltaMeters,
    double maxRotationDeltaDegrees) {

  public CadPrior {
    if (maxPositionDeltaMeters <= 0.0 || maxRotationDeltaDegrees <= 0.0) {
      throw new IllegalArgumentException("Tolerâncias do CAD Prior devem ser positivas.");
    }
  }
}