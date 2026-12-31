package frc.stasis.core.solver;

import frc.stasis.core.geometry.LimelightAxisConverter;
import frc.stasis.core.geometry.QuaternionAverager;
import frc.stasis.core.model.CadPrior;
import frc.stasis.core.model.CalibrationResult;
import frc.stasis.core.model.CameraSlot;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.util.Units;

/**
 * Aplica as travas de segurança obrigatórias antes da exportação:
 * <ul>
 *   <li>Consistência Multi-Pose (2C): resíduo máximo entre estacionamentos.</li>
 *   <li>Trava 8B (CAD Prior): desvio máximo permitido contra a pose nominal do CAD.</li>
 *   <li>Trava 8C (Validação Cruzada): concordância simultânea entre câmeras e gabarito real.</li>
 * </ul>
 */
public final class CalibrationValidator {

  public record Policy(
      int minRecommendedPoses,
      double maxInterPosePosResidualMeters,
      double maxInterPoseRotResidualDegrees,
      double maxCrossValGroundTruthPosErrMeters,
      double maxCrossValGroundTruthRotErrDegrees,
      double maxCrossValInterCameraPosDiffMeters,
      double maxCrossValInterCameraRotDiffDegrees) {

    public static Policy defaults() {
      return new Policy(
          2,
          0.008,  // 8 mm entre poses
          0.60,   // 0.60 deg entre poses
          0.010,  // 10 mm contra o gabarito na checagem ao vivo
          0.80,   // 0.80 deg contra o gabarito
          0.015,  // 15 mm de divergência máxima entre duas câmeras
          1.00);  // 1.00 deg entre duas câmeras
    }
  }

  public record CrossValidationReport(
      boolean passed,
      double maxGroundTruthPosErrMeters,
      double maxGroundTruthRotErrDegrees,
      double maxInterCameraPosDiffMeters,
      double maxInterCameraRotDiffDegrees,
      List<String> blockingErrors) {}

  private final Policy policy;

  public CalibrationValidator(Policy policy) {
    this.policy = policy;
  }

  /** Valida uma câmera individual (resíduo Multi-Pose + Trava 8B contra CAD Prior). */
  public CalibrationResult validateCamera(
      CameraSlot camera,
      MultiPoseSolver.SolverOutput solved,
      CadPrior cadPrior,
      int posesUsed) {

    List<String> errors = new ArrayList<>();
    Transform3d est = solved.robotToCamera();

    // 1) Quantidade de poses e resíduo inter-pose (2C)
    if (posesUsed < policy.minRecommendedPoses()) {
      errors.add(String.format(Locale.ROOT,
          "Apenas %d pose(s) coletada(s); mínimo exigido: %d.",
          posesUsed, policy.minRecommendedPoses()));
    }
    if (solved.maxPosResidualMeters() > policy.maxInterPosePosResidualMeters()) {
      errors.add(String.format(Locale.ROOT,
          "Resíduo posicional inter-pose alto: %.1f mm (limite %.1f mm). Verifique esquadro/tags.",
          solved.maxPosResidualMeters() * 1000.0,
          policy.maxInterPosePosResidualMeters() * 1000.0));
    }
    if (solved.maxRotResidualDegrees() > policy.maxInterPoseRotResidualDegrees()) {
      errors.add(String.format(Locale.ROOT,
          "Resíduo angular inter-pose alto: %.2f deg (limite %.2f deg).",
          solved.maxRotResidualDegrees(),
          policy.maxInterPoseRotResidualDegrees()));
    }

    // 2) Trava 8B contra o CAD Prior
    double cadPosDelta = 0.0;
    double cadRotDeltaDeg = 0.0;
    if (cadPrior != null) {
      cadPosDelta = est.getTranslation()
          .getDistance(cadPrior.nominalRobotToCamera().getTranslation());
      cadRotDeltaDeg = Units.radiansToDegrees(
          QuaternionAverager.angularDistanceRadians(
              est.getRotation(), cadPrior.nominalRobotToCamera().getRotation()));

      if (cadPosDelta > cadPrior.maxPositionDeltaMeters()) {
        errors.add(String.format(Locale.ROOT,
            "[8B] Delta de posição contra CAD excedido: %.1f mm (máx %.1f mm).",
            cadPosDelta * 1000.0, cadPrior.maxPositionDeltaMeters() * 1000.0));
      }
      if (cadRotDeltaDeg > cadPrior.maxRotationDeltaDegrees()) {
        errors.add(String.format(Locale.ROOT,
            "[8B] Delta angular contra CAD excedido: %.2f deg (máx %.2f deg).",
            cadRotDeltaDeg, cadPrior.maxRotationDeltaDegrees()));
      }
    }

    double[] llArray = LimelightAxisConverter.toLimelightRobotSpaceArray(est);
    return new CalibrationResult(
        camera,
        est,
        llArray,
        posesUsed,
        solved.maxPosResidualMeters(),
        solved.maxRotResidualDegrees(),
        cadPosDelta,
        cadRotDeltaDeg,
        List.copyOf(errors),
        errors.isEmpty());
  }

  /**
   * Trava 8C: após aplicar os offsets em modo de teste nas Limelights, verifica se todas concordam
   * com a pose conhecida do robô no gabarito e entre si.
   */
  public CrossValidationReport validateCrossCameraAgreement(
      Pose3d expectedRobotPoseInWorld,
      Map<CameraSlot, Pose3d> observedRobotPoseByCamera) {

    List<String> errors = new ArrayList<>();
    if (observedRobotPoseByCamera == null || observedRobotPoseByCamera.isEmpty()) {
      errors.add("[8C] Nenhuma leitura de validação cruzada recebida.");
      return new CrossValidationReport(false, 0, 0, 0, 0, errors);
    }

    double maxGtPos = 0.0;
    double maxGtRot = 0.0;
    for (var entry : observedRobotPoseByCamera.entrySet()) {
      CameraSlot cam = entry.getKey();
      Pose3d obs = entry.getValue();
      double posErr = obs.getTranslation().getDistance(expectedRobotPoseInWorld.getTranslation());
      double rotErr = Units.radiansToDegrees(
          QuaternionAverager.angularDistanceRadians(
              obs.getRotation(), expectedRobotPoseInWorld.getRotation()));

      maxGtPos = Math.max(maxGtPos, posErr);
      maxGtRot = Math.max(maxGtRot, rotErr);

      if (posErr > policy.maxCrossValGroundTruthPosErrMeters()) {
        errors.add(String.format(Locale.ROOT,
            "[8C] %s diverge %.1f mm do gabarito (limite %.1f mm).",
            cam.ntName(), posErr * 1000.0, policy.maxCrossValGroundTruthPosErrMeters() * 1000.0));
      }
      if (rotErr > policy.maxCrossValGroundTruthRotErrDegrees()) {
        errors.add(String.format(Locale.ROOT,
            "[8C] %s diverge %.2f deg do gabarito (limite %.2f deg).",
            cam.ntName(), rotErr, policy.maxCrossValGroundTruthRotErrDegrees()));
      }
    }

    // Concordância par-a-par entre câmeras
    double maxPairPos = 0.0;
    double maxPairRot = 0.0;
    var entries = new ArrayList<>(observedRobotPoseByCamera.entrySet());
    for (int i = 0; i < entries.size(); i++) {
      for (int j = i + 1; j < entries.size(); j++) {
        var a = entries.get(i);
        var b = entries.get(j);
        double posDiff = a.getValue().getTranslation().getDistance(b.getValue().getTranslation());
        double rotDiff = Units.radiansToDegrees(
            QuaternionAverager.angularDistanceRadians(
                a.getValue().getRotation(), b.getValue().getRotation()));

        maxPairPos = Math.max(maxPairPos, posDiff);
        maxPairRot = Math.max(maxPairRot, rotDiff);

        if (posDiff > policy.maxCrossValInterCameraPosDiffMeters()) {
          errors.add(String.format(Locale.ROOT,
              "[8C] Divergência entre %s e %s: %.1f mm (limite %.1f mm).",
              a.getKey().ntName(), b.getKey().ntName(),
              posDiff * 1000.0, policy.maxCrossValInterCameraPosDiffMeters() * 1000.0));
        }
        if (rotDiff > policy.maxCrossValInterCameraRotDiffDegrees()) {
          errors.add(String.format(Locale.ROOT,
              "[8C] Divergência angular entre %s e %s: %.2f deg (limite %.2f deg).",
              a.getKey().ntName(), b.getKey().ntName(),
              rotDiff, policy.maxCrossValInterCameraRotDiffDegrees()));
        }
      }
    }

    return new CrossValidationReport(
        errors.isEmpty(), maxGtPos, maxGtRot, maxPairPos, maxPairRot, List.copyOf(errors));
  }
}