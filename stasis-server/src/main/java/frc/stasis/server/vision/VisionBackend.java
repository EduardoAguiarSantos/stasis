package frc.stasis.server.vision;

import frc.stasis.core.model.ArenaProfile;
import frc.stasis.core.model.CameraSlot;
import frc.stasis.core.model.CameraWorldObservation;
import frc.stasis.core.model.VisionSourceMode;
import java.util.Optional;
import org.wpilib.math.geometry.Pose3d;

/**
 * Abstração de acesso às Limelights (NT4 + Telemetria AdvantageScope).
 */
public interface VisionBackend extends AutoCloseable {

  boolean isConnected();

  void setPipeline(CameraSlot camera, int pipelineIndex);

  /** Envia o array [forward, right, up, rollDeg, pitchDeg, yawDeg] para camerapose_robotspace_set. */
  void setCameraPoseRobotSpace(CameraSlot camera, double[] limelightPoseSet);

  /**
   * Lê a observação instantânea no referencial da arena:
   * - Durante coleta (offset zerado): representa ^W T_C.
   * - Durante validação cruzada 8C (offset aplicado): representa ^W T_R estimado pela câmera.
   */
  Optional<CameraWorldObservation> readObservation(
      CameraSlot camera,
      ArenaProfile arena,
      VisionSourceMode mode);

  void publishArenaTagsTelemetry(ArenaProfile arena);

  void publishExpectedRobotPose(Pose3d robotPoseInWorld);

  void publishCameraPoseTelemetry(CameraSlot camera, String subTopic, Pose3d poseInWorld);

  @Override
  void close();
}