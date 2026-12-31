package frc.stasis.core.geometry;

import java.util.List;
import org.ejml.simple.SimpleEVD;
import org.ejml.simple.SimpleMatrix;
import org.wpilib.math.geometry.Quaternion;
import org.wpilib.math.geometry.Rotation3d;

/**
 * Média ótima de rotações 3D em SO(3) pelo método de Markley (2007):
 * autovetor associado ao maior autovalor da matriz simétrica M = sum(w_i * q_i * q_i^T).
 */
public final class QuaternionAverager {
  private QuaternionAverager() {}

  public record RotationStats(Rotation3d mean, double rmsAngularErrorRadians) {}

  /** Calcula a média igualmente ponderada de uma lista de Rotation3d. */
  public static RotationStats average(List<Rotation3d> rotations) {
    if (rotations == null || rotations.isEmpty()) {
      throw new IllegalArgumentException("Lista de rotações não pode ser vazia.");
    }
    double[] uniformWeights = new double[rotations.size()];
    java.util.Arrays.fill(uniformWeights, 1.0);
    return averageWeighted(rotations, uniformWeights);
  }

  /** Calcula a média ponderada em SO(3) e a dispersão angular RMS em radianos. */
  public static RotationStats averageWeighted(List<Rotation3d> rotations, double[] weights) {
    if (rotations == null || rotations.isEmpty()) {
      throw new IllegalArgumentException("Lista de rotações não pode ser vazia.");
    }
    if (weights == null || weights.length != rotations.size()) {
      throw new IllegalArgumentException("Vetor de pesos deve ter o mesmo tamanho das rotações.");
    }

    double weightSum = 0.0;
    for (double w : weights) {
      if (w <= 0.0 || !Double.isFinite(w)) {
        throw new IllegalArgumentException("Todos os pesos devem ser finitos e positivos.");
      }
      weightSum += w;
    }

    // Monta a matriz acumulada 4x4: M = sum((w_i / sumW) * q_i * q_i^T)
    SimpleMatrix m = new SimpleMatrix(4, 4);
    for (int i = 0; i < rotations.size(); i++) {
      Quaternion q = rotations.get(i).getQuaternion().normalize();
      double wNorm = weights[i] / weightSum;
      double[] v = {q.getW(), q.getX(), q.getY(), q.getZ()};

      for (int r = 0; r < 4; r++) {
        for (int c = 0; c < 4; c++) {
          m.set(r, c, m.get(r, c) + wNorm * v[r] * v[c]);
        }
      }
    }

    // Extrai o autovetor do maior autovalor real
    SimpleEVD<SimpleMatrix> evd = m.eig();
    int bestIndex = -1;
    double bestEigenvalue = Double.NEGATIVE_INFINITY;
    for (int i = 0; i < evd.getNumberOfEigenvalues(); i++) {
      double val = evd.getEigenvalue(i).getReal();
      if (val > bestEigenvalue) {
        bestEigenvalue = val;
        bestIndex = i;
      }
    }

    SimpleMatrix eigVec = evd.getEigenVector(bestIndex);
    double qw = eigVec.get(0);
    double qx = eigVec.get(1);
    double qy = eigVec.get(2);
    double qz = eigVec.get(3);

    // Hemisfério canônico (w >= 0) para estabilidade numérica
    if (qw < 0.0) {
      qw = -qw;
      qx = -qx;
      qy = -qy;
      qz = -qz;
    }

    Quaternion meanQuat = new Quaternion(qw, qx, qy, qz).normalize();
    Rotation3d meanRot = new Rotation3d(meanQuat);

    // Dispersão angular RMS ponderada
    double weightedSqAngleSum = 0.0;
    for (int i = 0; i < rotations.size(); i++) {
      double angle = angularDistanceRadians(meanRot, rotations.get(i));
      weightedSqAngleSum += (weights[i] / weightSum) * angle * angle;
    }

    return new RotationStats(meanRot, Math.sqrt(weightedSqAngleSum));
  }

  /** Distância geodésica exata em SO(3) entre duas rotações, em radianos [0, pi]. */
  public static double angularDistanceRadians(Rotation3d a, Rotation3d b) {
    Quaternion qa = a.getQuaternion().normalize();
    Quaternion qb = b.getQuaternion().normalize();
    double dot = Math.abs(
        qa.getW() * qb.getW()
            + qa.getX() * qb.getX()
            + qa.getY() * qb.getY()
            + qa.getZ() * qb.getZ());
    double clamped = Math.min(1.0, Math.max(0.0, dot));
    return 2.0 * Math.acos(clamped);
  }
}