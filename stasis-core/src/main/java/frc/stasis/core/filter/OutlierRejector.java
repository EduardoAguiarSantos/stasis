package frc.stasis.core.filter;

import frc.stasis.core.geometry.QuaternionAverager;
import frc.stasis.core.model.CameraWorldObservation;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;

/**
 * Rejeição estatística robusta contra glitches de PnP usando pré-filtro de tags + MAD 3D.
 */
public final class OutlierRejector {
  private static final double MAD_TO_SIGMA = 1.4826;
  private static final double MIN_POS_SIGMA_FLOOR_METERS = 0.0005; // 0.5 mm
  private static final double MIN_ROT_SIGMA_FLOOR_RAD = Math.toRadians(0.05);

  private OutlierRejector() {}

  public record Config(
      int minTags,
      double maxAmbiguity,
      double madMultiplier) {

    public static Config defaults() {
      return new Config(2, 0.20, 3.0);
    }
  }

  public static List<CameraWorldObservation> filter(
      List<CameraWorldObservation> rawObservations,
      Config config) {

    List<CameraWorldObservation> valid = rawObservations.stream()
        .filter(obs -> obs.hasValidTags(config.minTags(), config.maxAmbiguity()))
        .toList();

    if (valid.size() < 4) {
      return valid;
    }

    // 1) Mediana coordenada a coordenada da posição
    int n = valid.size();
    double[] xs = new double[n];
    double[] ys = new double[n];
    double[] zs = new double[n];
    for (int i = 0; i < n; i++) {
      Translation3d t = valid.get(i).cameraPoseInWorld().getTranslation();
      xs[i] = t.getX();
      ys[i] = t.getY();
      zs[i] = t.getZ();
    }
    Translation3d medianPos = new Translation3d(median(xs), median(ys), median(zs));

    // Distâncias euclidianas à mediana + MAD posicional
    double[] posDists = new double[n];
    for (int i = 0; i < n; i++) {
      posDists[i] = valid.get(i).cameraPoseInWorld().getTranslation().getDistance(medianPos);
    }
    double posSigma = Math.max(MAD_TO_SIGMA * median(posDists), MIN_POS_SIGMA_FLOOR_METERS);
    double posLimit = config.madMultiplier() * posSigma;

    List<CameraWorldObservation> posInliers = new ArrayList<>(n);
    for (int i = 0; i < n; i++) {
      if (posDists[i] <= posLimit) {
        posInliers.add(valid.get(i));
      }
    }

    if (posInliers.size() < 4) {
      return posInliers;
    }

    // 2) MAD angular em SO(3) contra a média de Markley dos inliers posicionais
    List<Rotation3d> rots = posInliers.stream()
        .map(o -> o.cameraPoseInWorld().getRotation())
        .toList();
    Rotation3d refRot = QuaternionAverager.average(rots).mean();

    double[] angDists = new double[posInliers.size()];
    for (int i = 0; i < posInliers.size(); i++) {
      angDists[i] = QuaternionAverager.angularDistanceRadians(refRot, rots.get(i));
    }
    double rotSigma = Math.max(MAD_TO_SIGMA * median(angDists), MIN_ROT_SIGMA_FLOOR_RAD);
    double rotLimit = config.madMultiplier() * rotSigma;

    List<CameraWorldObservation> finalInliers = new ArrayList<>(posInliers.size());
    for (int i = 0; i < posInliers.size(); i++) {
      if (angDists[i] <= rotLimit) {
        finalInliers.add(posInliers.get(i));
      }
    }
    return finalInliers;
  }

  private static double median(double[] values) {
    double[] copy = Arrays.copyOf(values, values.length);
    Arrays.sort(copy);
    int mid = copy.length / 2;
    if (copy.length % 2 == 0) {
      return 0.5 * (copy[mid - 1] + copy[mid]);
    }
    return copy[mid];
  }
}