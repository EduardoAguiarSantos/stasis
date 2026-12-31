package frc.stasis.core.solver;

import frc.stasis.core.geometry.LimelightAxisConverter;
import frc.stasis.core.geometry.QuaternionAverager;
import frc.stasis.core.model.PoseCapture;
import java.util.ArrayList;
import java.util.List;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.Units;

/**
 * Solver Multi-Pose em SE(3) (2C).
 * Funde K capturas de estacionamento usando ponderação inversa à variância (translação ponderada +
 * média de Markley em SO(3)) e calcula o resíduo geométrico de cada pose contra o modelo global.
 */
public final class MultiPoseSolver {
  private static final double VARIANCE_FLOOR = 1e-6;

  private MultiPoseSolver() {}

  public record PoseResidual(
      String dockLabel,
      double positionErrorMeters,
      double rotationErrorDegrees) {}

  public record SolverOutput(
      Transform3d robotToCamera,
      double maxPosResidualMeters,
      double maxRotResidualDegrees,
      List<PoseResidual> perPoseResiduals) {}

  public static SolverOutput solve(List<PoseCapture> captures) {
    if (captures == null || captures.isEmpty()) {
      throw new IllegalArgumentException("É necessário ao menos uma captura travada para resolver.");
    }

    int k = captures.size();
    List<Transform3d> individualEstimates = new ArrayList<>(k);
    List<Rotation3d> rotations = new ArrayList<>(k);
    double[] weights = new double[k];
    double weightSum = 0.0;

    for (int i = 0; i < k; i++) {
      PoseCapture cap = captures.get(i);
      Transform3d est = LimelightAxisConverter.solveRobotToCamera(
          cap.robotPoseInWorld(), cap.meanCameraPoseInWorld());
      individualEstimates.add(est);
      rotations.add(est.getRotation());

      // Ponderação inversa à variância combinada (1 rad ~ 0.5 m de alavanca média no chassi)
      double combinedVar =
          cap.positionStdMeters() * cap.positionStdMeters()
              + Math.pow(0.5 * cap.rotationStdRadians(), 2)
              + VARIANCE_FLOOR;
      double w = 1.0 / combinedVar;
      weights[i] = w;
      weightSum += w;
    }

    double meanX = 0.0;
    double meanY = 0.0;
    double meanZ = 0.0;
    for (int i = 0; i < k; i++) {
      double wNorm = weights[i] / weightSum;
      Translation3d t = individualEstimates.get(i).getTranslation();
      meanX += wNorm * t.getX();
      meanY += wNorm * t.getY();
      meanZ += wNorm * t.getZ();
    }

    Rotation3d meanRot = QuaternionAverager.averageWeighted(rotations, weights).mean();
    Transform3d solved = new Transform3d(new Translation3d(meanX, meanY, meanZ), meanRot);

    // Resíduos inter-pose: compara a pose prevista da câmera no mundo com a pose medida
    List<PoseResidual> residuals = new ArrayList<>(k);
    double maxPosErr = 0.0;
    double maxRotErrDeg = 0.0;

    for (PoseCapture cap : captures) {
      Pose3d predictedCamWorld = cap.robotPoseInWorld().transformBy(solved);
      double posErr = predictedCamWorld.getTranslation()
          .getDistance(cap.meanCameraPoseInWorld().getTranslation());
      double rotErrDeg = Units.radiansToDegrees(
          QuaternionAverager.angularDistanceRadians(
              predictedCamWorld.getRotation(), cap.meanCameraPoseInWorld().getRotation()));

      residuals.add(new PoseResidual(cap.dockPose().label(), posErr, rotErrDeg));
      maxPosErr = Math.max(maxPosErr, posErr);
      maxRotErrDeg = Math.max(maxRotErrDeg, rotErrDeg);
    }

    return new SolverOutput(solved, maxPosErr, maxRotErrDeg, residuals);
  }
}