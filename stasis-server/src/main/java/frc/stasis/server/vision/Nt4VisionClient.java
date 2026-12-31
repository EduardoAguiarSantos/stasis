package frc.stasis.server.vision;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import frc.stasis.core.geometry.LimelightAxisConverter;
import frc.stasis.core.geometry.RawTagPoseEstimator;
import frc.stasis.core.model.ArenaProfile;
import frc.stasis.core.model.CameraSlot;
import frc.stasis.core.model.CameraWorldObservation;
import frc.stasis.core.model.VisionSourceMode;
import java.util.ArrayList;
import java.util.EnumMap;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Quaternion;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.networktables.DoubleArrayPublisher;
import org.wpilib.networktables.DoubleArraySubscriber;
import org.wpilib.networktables.DoublePublisher;
import org.wpilib.networktables.DoubleSubscriber;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringSubscriber;
import org.wpilib.networktables.TimestampedDoubleArray;

/**
 * Cliente NT4 (WPILib 2027) com suporte Dual-Mode (MegaTag1 + Emergência via Raw Tags)
 * e publicação de telemetria 3D para o AdvantageScope em /Stasis/.
 */
public final class Nt4VisionClient implements VisionBackend {
  private static final ObjectMapper MAPPER = new ObjectMapper();
  private static final double EMERGENCY_MAX_AMBIGUITY = 0.25;

  private record CameraHandles(
      DoubleArraySubscriber botposeSub,
      DoubleArraySubscriber rawFiducialsSub,
      DoubleArraySubscriber targetPoseCamSpaceSub,
      DoubleSubscriber primaryTagIdSub,
      DoubleSubscriber targetAreaSub,
      StringSubscriber jsonDumpSub,
      DoublePublisher pipelinePub,
      DoubleArrayPublisher cameraPoseSetPub) {

    void close() {
      botposeSub.close();
      rawFiducialsSub.close();
      targetPoseCamSpaceSub.close();
      primaryTagIdSub.close();
      targetAreaSub.close();
      jsonDumpSub.close();
      pipelinePub.close();
      cameraPoseSetPub.close();
    }
  }

  private final NetworkTableInstance nt;
  private final NetworkTable stasisTable;
  private final Map<CameraSlot, CameraHandles> handles = new EnumMap<>(CameraSlot.class);
  private final Map<CameraSlot, Long> lastBotposeTimestampUs = new EnumMap<>(CameraSlot.class);
  private final Map<String, DoubleArrayPublisher> telemetryPublishers = new HashMap<>();

  public Nt4VisionClient(int teamNumber, String serverOverrideHost, List<CameraSlot> cameras) {
    this.nt = NetworkTableInstance.getDefault();
    this.nt.startClient("StasisCalibrator");
    if (serverOverrideHost != null && !serverOverrideHost.isBlank()) {
      this.nt.setServer(serverOverrideHost);
    } else {
      this.nt.setServerTeam(String.valueOf(teamNumber));
    }
    this.stasisTable = nt.getTable("Stasis");

    for (CameraSlot slot : cameras) {
      NetworkTable llTable = nt.getTable(slot.ntName());
      handles.put(slot, new CameraHandles(
          llTable.getDoubleArrayTopic("botpose").subscribe(new double[0]),
          llTable.getDoubleArrayTopic("rawfiducials").subscribe(new double[0]),
          llTable.getDoubleArrayTopic("targetpose_cameraspace").subscribe(new double[0]),
          llTable.getDoubleTopic("tid").subscribe(-1.0),
          llTable.getDoubleTopic("ta").subscribe(0.0),
          llTable.getStringTopic("json").subscribe(""),
          llTable.getDoubleTopic("pipeline").publish(),
          llTable.getDoubleArrayTopic("camerapose_robotspace_set").publish()));
    }
  }

  @Override
  public boolean isConnected() {
    return nt.isConnected();
  }

  @Override
  public void setPipeline(CameraSlot camera, int pipelineIndex) {
    CameraHandles h = handles.get(camera);
    if (h != null) {
      h.pipelinePub().set(pipelineIndex);
      nt.flush();
    }
  }

  @Override
  public void setCameraPoseRobotSpace(CameraSlot camera, double[] limelightPoseSet) {
    CameraHandles h = handles.get(camera);
    if (h != null) {
      h.cameraPoseSetPub().set(limelightPoseSet);
      nt.flush();
    }
  }

  @Override
  public Optional<CameraWorldObservation> readObservation(
      CameraSlot camera,
      ArenaProfile arena,
      VisionSourceMode mode) {
    CameraHandles h = handles.get(camera);
    if (h == null) {
      return Optional.empty();
    }

    return switch (mode) {
      case MEGATAG1_FMAP -> readMegaTag1(camera, h);
      case RAW_TAGS_EMERGENCY -> readRawTagsEmergency(camera, h, arena);
    };
  }

  private Optional<CameraWorldObservation> readMegaTag1(CameraSlot camera, CameraHandles h) {
    TimestampedDoubleArray atomic = h.botposeSub().getAtomic();
    double[] arr = atomic.value;
    if (arr.length < 11) {
      return Optional.empty();
    }

    // Evita reprocessar o mesmo frame parado caso a câmera esteja a uma taxa menor que 50 Hz
    Long prevTs = lastBotposeTimestampUs.get(camera);
    if (prevTs != null && prevTs == atomic.timestamp) {
      return Optional.empty();
    }
    lastBotposeTimestampUs.put(camera, atomic.timestamp);

    int tagCount = (int) Math.round(arr[7]);
    if (tagCount <= 0) {
      return Optional.empty();
    }

    double avgDist = arr[9];
    double maxAmbiguity = extractMaxAmbiguity(h.rawFiducialsSub().get());
    Pose3d pose = LimelightAxisConverter.fromBotPoseWpiBlueArray(arr);
    double timestampSeconds = atomic.timestamp * 1e-6;

    return Optional.of(new CameraWorldObservation(
        camera,
        timestampSeconds,
        pose,
        tagCount,
        maxAmbiguity,
        avgDist,
        VisionSourceMode.MEGATAG1_FMAP));
  }

  private Optional<CameraWorldObservation> readRawTagsEmergency(
      CameraSlot camera,
      CameraHandles h,
      ArenaProfile arena) {

    double nowSeconds = System.nanoTime() * 1e-9;
    Map<Integer, Double> ambiguityById = extractAmbiguityByTagId(h.rawFiducialsSub().get());
    var detections = new ArrayList<RawTagPoseEstimator.RawTagDetection>();

    // 1) Caminho preferencial no modo emergência: JSON dump com TODAS as tags visíveis
    String jsonDump = h.jsonDumpSub().get();
    if (jsonDump != null && !jsonDump.isBlank()) {
      try {
        JsonNode root = MAPPER.readTree(jsonDump);
        JsonNode fiducials = root.path("Results").path("Fiducial");
        if (fiducials.isArray()) {
          for (JsonNode f : fiducials) {
            int id = f.path("fID").asInt(-1);
            JsonNode t6tCs = f.path("t6t_cs");
            if (id >= 0 && t6tCs.isArray() && t6tCs.size() >= 6) {
              double[] cvPose = new double[6];
              for (int i = 0; i < 6; i++) {
                cvPose[i] = t6tCs.get(i).asDouble();
              }
              double ta = f.path("ta").asDouble(0.5);
              double amb = ambiguityById.getOrDefault(id, 0.05);
              detections.add(new RawTagPoseEstimator.RawTagDetection(id, cvPose, amb, ta));
            }
          }
        }
      } catch (Exception ignored) {
        // Cai para o fallback de tag primária abaixo
      }
    }

    // 2) Fallback mínimo: tag primária via targetpose_cameraspace + tid
    if (detections.isEmpty()) {
      int tid = (int) Math.round(h.primaryTagIdSub().get());
      double[] t6t = h.targetPoseCamSpaceSub().get();
      if (tid >= 0 && t6t.length >= 6) {
        double amb = ambiguityById.getOrDefault(tid, 0.05);
        double ta = Math.max(h.targetAreaSub().get(), 0.1);
        detections.add(new RawTagPoseEstimator.RawTagDetection(tid, t6t, amb, ta));
      }
    }

    return RawTagPoseEstimator.estimateCameraInWorld(
        camera, nowSeconds, arena, detections, EMERGENCY_MAX_AMBIGUITY);
  }

  /** Extrai a maior ambiguidade do array flat rawfiducials (blocos de 7 doubles por tag). */
  private static double extractMaxAmbiguity(double[] rawFiducials) {
    if (rawFiducials == null || rawFiducials.length < 7) {
      return 0.0;
    }
    double max = 0.0;
    for (int i = 0; i + 6 < rawFiducials.length; i += 7) {
      max = Math.max(max, rawFiducials[i + 6]);
    }
    return max;
  }

  private static Map<Integer, Double> extractAmbiguityByTagId(double[] rawFiducials) {
    Map<Integer, Double> map = new HashMap<>();
    if (rawFiducials == null || rawFiducials.length < 7) {
      return map;
    }
    for (int i = 0; i + 6 < rawFiducials.length; i += 7) {
      int id = (int) Math.round(rawFiducials[i]);
      map.put(id, rawFiducials[i + 6]);
    }
    return map;
  }

  @Override
  public void publishArenaTagsTelemetry(ArenaProfile arena) {
    for (ArenaProfile.TagSpec tag : arena.tags()) {
      publishPoseArray("ArenaTags/Tag_" + tag.id(), tag.poseInArena());
    }
  }

  @Override
  public void publishExpectedRobotPose(Pose3d robotPoseInWorld) {
    publishPoseArray("ExpectedRobotPose", robotPoseInWorld);
  }

  @Override
  public void publishCameraPoseTelemetry(CameraSlot camera, String subTopic, Pose3d poseInWorld) {
    publishPoseArray("Cameras/" + camera.ntName() + "/" + subTopic, poseInWorld);
  }

  private void publishPoseArray(String key, Pose3d pose) {
    DoubleArrayPublisher pub = telemetryPublishers.computeIfAbsent(
        key, k -> stasisTable.getDoubleArrayTopic(k).publish());
    Translation3d t = pose.getTranslation();
    Quaternion q = pose.getRotation().getQuaternion().normalize();
    // Formato nativo AdvantageScope 3D Pose (NumberArray): [x, y, z, qw, qx, qy, qz]
    pub.set(new double[] {t.getX(), t.getY(), t.getZ(), q.getW(), q.getX(), q.getY(), q.getZ()});
  }

  @Override
  public void close() {
    for (CameraHandles h : handles.values()) {
      h.close();
    }
    for (DoubleArrayPublisher pub : telemetryPublishers.values()) {
      pub.close();
    }
    handles.clear();
    telemetryPublishers.clear();
  }
}