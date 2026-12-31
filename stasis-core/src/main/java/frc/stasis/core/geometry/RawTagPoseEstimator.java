package frc.stasis.core.geometry;

import frc.stasis.core.model.ArenaProfile;
import frc.stasis.core.model.CameraSlot;
import frc.stasis.core.model.CameraWorldObservation;
import frc.stasis.core.model.VisionSourceMode;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Quaternion;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.Units;

/**
 * Modo de emergência (RAW_TAGS_EMERGENCY): reconstrói ^W T_C localmente no Java a partir das
 * detecções cruas de AprilTags (t6t_cs / targetpose_cameraspace) sem depender de .fmap.
 *
 * <p>Mudança de base exata em SO(3):
 * <ul>
 *   <li>Camera CV (+X dir, +Y baixo, +Z frente) -> Camera NWU (+X frente, +Y esq, +Z cima)</li>
 *   <li>Tag NWU (+X saindo da face, +Y esquerda de quem sai, +Z cima) -> Tag CV (+X dir, +Y baixo, +Z entrando)</li>
 * </ul>
 */
public final class RawTagPoseEstimator {

  /** Quatérnion unitário da matriz M (CV -> NWU): [+Z_cv, -X_cv, -Y_cv]. */
  private static final Quaternion Q_CV_TO_NWU = new Quaternion(0.5, -0.5, 0.5, -0.5);

  /** Quatérnion unitário da matriz P (Tag NWU -> Tag CV): leva normal +X_tag para -Z_cv. */
  private static final Quaternion Q_TAG_NWU_TO_CV = new Quaternion(0.5, 0.5, 0.5, -0.5);

  private RawTagPoseEstimator() {}

  /**
   * Detecção crua de uma AprilTag vinda do JSON da Limelight (campo {@code Fiducial.t6t_cs})
   * ou do tópico NT {@code targetpose_cameraspace}.
   *
   * @param tagId ID da AprilTag.
   * @param targetPoseCameraSpace Array [tx, ty, tz, rxDeg, ryDeg, rzDeg] no frame da câmera (CV).
   * @param ambiguity Ambiguidade de PnP [0, 1] (se indisponível, usar 0.0).
   * @param areaPercent Área relativa da tag na imagem (ta) usada para ponderação.
   */
  public record RawTagDetection(
      int tagId,
      double[] targetPoseCameraSpace,
      double ambiguity,
      double areaPercent) {}

  /**
   * Converte {@code targetpose_cameraspace} da Limelight (CV) para {@code ^C T_T} em WPILib NWU.
   */
  public static Transform3d cameraSpaceCvToNwuTransform(double[] targetPoseCameraSpace) {
    if (targetPoseCameraSpace == null || targetPoseCameraSpace.length < 6) {
      throw new IllegalArgumentException("targetpose_cameraspace deve ter 6 elementos.");
    }

    // Translação: x_nwu = +z_cv, y_nwu = -x_cv, z_nwu = -y_cv
    Translation3d translationNwu = new Translation3d(
        targetPoseCameraSpace[2],
        -targetPoseCameraSpace[0],
        -targetPoseCameraSpace[1]);

    // Rotação no frame CV (Euler XYZ em radianos) -> R_nwu = M * R_cv * P
    Rotation3d rotCv = new Rotation3d(
        Units.degreesToRadians(targetPoseCameraSpace[3]),
        Units.degreesToRadians(targetPoseCameraSpace[4]),
        Units.degreesToRadians(targetPoseCameraSpace[5]));

    Quaternion qNwu = Q_CV_TO_NWU
        .times(rotCv.getQuaternion().normalize())
        .times(Q_TAG_NWU_TO_CV)
        .normalize();

    return new Transform3d(translationNwu, new Rotation3d(qNwu));
  }

  /**
   * Inverso analítico útil para testes sintéticos: converte {@code ^C T_T} (NWU) para o array CV
   * [tx, ty, tz, rxDeg, ryDeg, rzDeg] publicado pela Limelight.
   */
  public static double[] nwuTransformToCameraSpaceCv(Transform3d camToTagNwu) {
    Translation3d tNwu = camToTagNwu.getTranslation();
    double txCv = -tNwu.getY();
    double tyCv = -tNwu.getZ();
    double tzCv = tNwu.getX();

    Quaternion qCv = Q_CV_TO_NWU.inverse()
        .times(camToTagNwu.getRotation().getQuaternion().normalize())
        .times(Q_TAG_NWU_TO_CV.inverse())
        .normalize();
    Rotation3d rotCv = new Rotation3d(qCv);

    return new double[] {
      txCv,
      tyCv,
      tzCv,
      Units.radiansToDegrees(rotCv.getX()),
      Units.radiansToDegrees(rotCv.getY()),
      Units.radiansToDegrees(rotCv.getZ())
    };
  }

  /**
   * Funde múltiplas detecções cruas contra o ArenaProfile e emite um CameraWorldObservation idêntico
   * ao do modo MegaTag1.
   */
  public static Optional<CameraWorldObservation> estimateCameraInWorld(
      CameraSlot camera,
      double timestampSeconds,
      ArenaProfile arena,
      List<RawTagDetection> detections,
      double maxAllowedAmbiguity) {

    if (detections == null || detections.isEmpty()) {
      return Optional.empty();
    }

    Map<Integer, Pose3d> tagMap = new HashMap<>();
    for (ArenaProfile.TagSpec tag : arena.tags()) {
      tagMap.put(tag.id(), tag.poseInArena());
    }

    var camPoses = new ArrayList<Pose3d>();
    var rotations = new ArrayList<Rotation3d>();
    var weightList = new ArrayList<Double>();

    double maxAmbiguity = 0.0;
    double distSum = 0.0;

    for (RawTagDetection det : detections) {
      Pose3d tagInWorld = tagMap.get(det.tagId());
      if (tagInWorld == null || det.ambiguity() > maxAllowedAmbiguity) {
        continue;
      }

      Transform3d camToTagNwu = cameraSpaceCvToNwuTransform(det.targetPoseCameraSpace());
      // ^W T_C = ^W T_T * (^C T_T)^(-1)
      Pose3d camInWorld = tagInWorld.transformBy(camToTagNwu.inverse());

      double dist = camToTagNwu.getTranslation().getNorm();
      double areaWeight = Math.max(det.areaPercent(), 0.05);
      double ambiguityPenalty = 1.0 / (0.05 + Math.max(0.0, det.ambiguity()));
      double distPenalty = 1.0 / Math.max(0.25, dist * dist);

      camPoses.add(camInWorld);
      rotations.add(camInWorld.getRotation());
      weightList.add(areaWeight * ambiguityPenalty * distPenalty);

      maxAmbiguity = Math.max(maxAmbiguity, det.ambiguity());
      distSum += dist;
    }

    if (camPoses.isEmpty()) {
      return Optional.empty();
    }

    double[] weights = new double[weightList.size()];
    double weightSum = 0.0;
    for (int i = 0; i < weightList.size(); i++) {
      weights[i] = weightList.get(i);
      weightSum += weights[i];
    }

    double sumX = 0.0;
    double sumY = 0.0;
    double sumZ = 0.0;
    for (int i = 0; i < camPoses.size(); i++) {
      double wNorm = weights[i] / weightSum;
      Translation3d t = camPoses.get(i).getTranslation();
      sumX += wNorm * t.getX();
      sumY += wNorm * t.getY();
      sumZ += wNorm * t.getZ();
    }

    Rotation3d meanRot = QuaternionAverager.averageWeighted(rotations, weights).mean();
    Pose3d fusedCamPose = new Pose3d(new Translation3d(sumX, sumY, sumZ), meanRot);

    return Optional.of(new CameraWorldObservation(
        camera,
        timestampSeconds,
        fusedCamPose,
        camPoses.size(),
        maxAmbiguity,
        distSum / camPoses.size(),
        VisionSourceMode.RAW_TAGS_EMERGENCY));
  }
}