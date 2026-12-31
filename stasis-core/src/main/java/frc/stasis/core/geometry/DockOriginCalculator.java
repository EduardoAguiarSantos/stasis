package frc.stasis.core.geometry;

import frc.stasis.core.model.DockPoseSpec;
import frc.stasis.core.model.DockingJigSpec;
import frc.stasis.core.model.RobotGeometry;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;

/**
 * Calcula a pose real (^W T_R) do centro geométrico do robô no mundo a partir do canto do esquadro,
 * dimensões do chassi, presença de bumpers e orientação do estacionamento (7G).
 */
public final class DockOriginCalculator {
  private DockOriginCalculator() {}

  public static Pose2d computeRobotPose2d(
      DockingJigSpec jig,
      RobotGeometry geometry,
      DockPoseSpec dockPose) {

    double length = geometry.effectiveLengthMeters(dockPose.withBumpers());
    double width = geometry.effectiveWidthMeters(dockPose.withBumpers());

    Rotation2d thetaRel = dockPose.robotHeadingRelativeToJig();
    double absCos = Math.abs(thetaRel.getCos());
    double absSin = Math.abs(thetaRel.getSin());

    // Semi-extensões do bounding box rotacionado ao longo dos eixos +X e +Y do esquadro
    double halfExtentX = 0.5 * length * absCos + 0.5 * width * absSin;
    double halfExtentY = 0.5 * length * absSin + 0.5 * width * absCos;

    Transform2d jigToRobot = new Transform2d(
        new Translation2d(halfExtentX, halfExtentY),
        thetaRel);

    return jig.cornerPoseInWorld().transformBy(jigToRobot);
  }

  /** Retorna ^W T_R em 3D assumindo piso nivelado (z = 0, roll = 0, pitch = 0). */
  public static Pose3d computeRobotPose3d(
      DockingJigSpec jig,
      RobotGeometry geometry,
      DockPoseSpec dockPose) {
    return new Pose3d(computeRobotPose2d(jig, geometry, dockPose));
  }
}