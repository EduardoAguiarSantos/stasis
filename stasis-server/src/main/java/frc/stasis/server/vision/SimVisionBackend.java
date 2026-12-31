package frc.stasis.server.vision;

import frc.stasis.core.geometry.LimelightAxisConverter;
import frc.stasis.core.model.ArenaProfile;
import frc.stasis.core.model.CameraSlot;
import frc.stasis.core.model.CameraWorldObservation;
import frc.stasis.core.model.RobotProfile;
import frc.stasis.core.model.VisionSourceMode;
import java.util.EnumMap;
import java.util.Map;
import java.util.Optional;
import java.util.Random;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.Units;

/**
 * Backend simulado ativado via flag --sim.
 * Emula Limelights com pequeno desvio mecânico real em relação ao CAD + ruído gaussiano.
 */
public final class SimVisionBackend implements VisionBackend {
  private final Map<CameraSlot, Transform3d> trueRobotToCam = new EnumMap<>(CameraSlot.class);
  private final Map<CameraSlot, Transform3d> appliedOffset = new EnumMap<>(CameraSlot.class);
  private final Random rng = new Random(2027L);
  private volatile Pose3d currentRobotPose = Pose3d.ZERO;
  private double simClockSeconds = 0.0;

  public SimVisionBackend(RobotProfile profile) {
    int idx = 0;
    for (RobotProfile.CameraConfig cam : profile.cameras()) {
      Transform3d nominal = cam.cadPrior() != null
          ? cam.cadPrior().nominalRobotToCamera()
          : new Transform3d(new Translation3d(0.28, 0.0, 0.40), Rotation3d.ZERO);

      // Injeta um desvio físico realista (~4 mm e ~0.6 deg) em relação ao CAD nominal
      double sign = (idx % 2 == 0) ? 1.0 : -1.0;
      Transform3d trueTransform = new Transform3d(
          nominal.getTranslation().plus(new Translation3d(0.003 * sign, -0.002 * sign, 0.002)),
          nominal.getRotation().rotateBy(new Rotation3d(
              Units.degreesToRadians(0.25 * sign),
              Units.degreesToRadians(-0.40),
              Units.degreesToRadians(0.55 * sign))));

      trueRobotToCam.put(cam.slot(), trueTransform);
      appliedOffset.put(cam.slot(), Transform3d.ZERO);
      idx++;
    }
  }

  @Override
  public boolean isConnected() {
    return true;
  }

  @Override
  public void setPipeline(CameraSlot camera, int pipelineIndex) {
    // Sem efeito físico no simulador
  }

  @Override
  public void setCameraPoseRobotSpace(CameraSlot camera, double[] limelightPoseSet) {
    appliedOffset.put(camera, LimelightAxisConverter.fromLimelightRobotSpaceArray(limelightPoseSet));
  }

  @Override
  public Optional<CameraWorldObservation> readObservation(
      CameraSlot camera, ArenaProfile arena, VisionSourceMode mode) {
    Transform3d trueCam = trueRobotToCam.get(camera);
    if (trueCam == null) {
      return Optional.empty();
    }

    simClockSeconds += 0.02;
    Transform3d offset = appliedOffset.getOrDefault(camera, Transform3d.ZERO);

    Pose3d camWorld = currentRobotPose.transformBy(trueCam);
    Pose3d reported = camWorld.transformBy(offset.inverse());

    // Ruído gaussiano realista de MegaTag1 com 2-3 tags a ~1.5 m
    Pose3d noisy = new Pose3d(
        reported.getTranslation().plus(new Translation3d(
            rng.nextGaussian() * 0.00035,
            rng.nextGaussian() * 0.00035,
            rng.nextGaussian() * 0.00035)),
        reported.getRotation().rotateBy(new Rotation3d(
            Units.degreesToRadians(rng.nextGaussian() * 0.035),
            Units.degreesToRadians(rng.nextGaussian() * 0.035),
            Units.degreesToRadians(rng.nextGaussian() * 0.035))));

    return Optional.of(new CameraWorldObservation(
        camera, simClockSeconds, noisy, 3, 0.04, 1.55, mode));
  }

  @Override
  public void publishArenaTagsTelemetry(ArenaProfile arena) {}

  @Override
  public void publishExpectedRobotPose(Pose3d robotPoseInWorld) {
    this.currentRobotPose = robotPoseInWorld;
  }

  @Override
  public void publishCameraPoseTelemetry(CameraSlot camera, String subTopic, Pose3d poseInWorld) {}

  @Override
  public void close() {}
}