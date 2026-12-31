package frc.stasis.core.model;

/**
 * Dimensões físicas do robô em metros no referencial do chassi (NWU).
 *
 * @param frameLengthMeters Comprimento do frame ao longo do eixo +X (frente-trás).
 * @param frameWidthMeters Largura do frame ao longo do eixo +Y (esquerda-direita).
 * @param bumperThicknessMeters Espessura de UM lado do bumper (aplicada nos dois lados).
 */
public record RobotGeometry(
    double frameLengthMeters,
    double frameWidthMeters,
    double bumperThicknessMeters) {

  public RobotGeometry {
    if (frameLengthMeters <= 0.0 || frameWidthMeters <= 0.0) {
      throw new IllegalArgumentException("Dimensões do frame devem ser positivas.");
    }
    if (bumperThicknessMeters < 0.0) {
      throw new IllegalArgumentException("Espessura do bumper não pode ser negativa.");
    }
  }

  public double effectiveLengthMeters(boolean withBumpers) {
    return frameLengthMeters + (withBumpers ? 2.0 * bumperThicknessMeters : 0.0);
  }

  public double effectiveWidthMeters(boolean withBumpers) {
    return frameWidthMeters + (withBumpers ? 2.0 * bumperThicknessMeters : 0.0);
  }
}