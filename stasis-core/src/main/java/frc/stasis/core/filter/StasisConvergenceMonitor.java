package frc.stasis.core.filter;

import frc.stasis.core.geometry.QuaternionAverager;
import frc.stasis.core.model.CameraSlot;
import frc.stasis.core.model.CameraWorldObservation;
import frc.stasis.core.model.DockPoseSpec;
import frc.stasis.core.model.PoseCapture;
import frc.stasis.core.model.VisionSourceMode;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Deque;
import java.util.List;
import java.util.Optional;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.Units;

/**
 * Máquina de estados do "Modo Stasis" (3C).
 * Acumula frames em janela deslizante e trava automaticamente quando posição e rotação
 * permanecem abaixo dos limiares de desvio padrão durante {@code requiredHoldSeconds}.
 */
public final class StasisConvergenceMonitor {

  public enum State {
    WAITING_FOR_TAGS,
    COLLECTING,
    STABILIZING,
    LOCKED
  }

  public record Config(
      int windowSize,
      int minInliers,
      double maxPosStdMeters,
      double maxRotStdDegrees,
      double requiredHoldSeconds,
      OutlierRejector.Config outlierConfig) {

    public static Config defaults() {
      return new Config(
          60,
          30,
          0.0015, // 1.5 mm
          0.20,   // 0.20 deg
          1.0,    // 1.0 s contínuo
          OutlierRejector.Config.defaults());
    }
  }

  public record StatusSnapshot(
      CameraSlot camera,
      State state,
      int rawWindowCount,
      int inlierCount,
      int lastTagCount,
      double posStdMeters,
      double rotStdDegrees,
      double stabilityProgress,
      Pose3d currentMeanPose) {}

  private final CameraSlot camera;
  private final Config config;
  private final Deque<CameraWorldObservation> window = new ArrayDeque<>();

  private State state = State.WAITING_FOR_TAGS;
  private Double stableSinceSeconds = null;
  private int lastTagCount = 0;
  private double lastPosStdMeters = Double.POSITIVE_INFINITY;
  private double lastRotStdRadians = Double.POSITIVE_INFINITY;
  private int lastInlierCount = 0;
  private Pose3d currentMeanPose = Pose3d.ZERO;
  private VisionSourceMode lastSourceMode = VisionSourceMode.MEGATAG1_FMAP;
  private double lastTimestampSeconds = 0.0;

  public StasisConvergenceMonitor(CameraSlot camera, Config config) {
    this.camera = camera;
    this.config = config;
  }

  public void reset() {
    window.clear();
    state = State.WAITING_FOR_TAGS;
    stableSinceSeconds = null;
    lastTagCount = 0;
    lastPosStdMeters = Double.POSITIVE_INFINITY;
    lastRotStdRadians = Double.POSITIVE_INFINITY;
    lastInlierCount = 0;
    currentMeanPose = Pose3d.ZERO;
  }

  public StatusSnapshot update(CameraWorldObservation obs) {
    if (state == State.LOCKED) {
      return snapshot();
    }

    lastTagCount = obs.tagCount();
    lastSourceMode = obs.sourceMode();
    lastTimestampSeconds = obs.timestampSeconds();

    if (!obs.hasValidTags(config.outlierConfig().minTags(), config.outlierConfig().maxAmbiguity())) {
      stableSinceSeconds = null;
      if (window.isEmpty()) {
        state = State.WAITING_FOR_TAGS;
      }
      return snapshot();
    }

    window.addLast(obs);
    while (window.size() > config.windowSize()) {
      window.removeFirst();
    }

    List<CameraWorldObservation> inliers = OutlierRejector.filter(
        new ArrayList<>(window), config.outlierConfig());
    lastInlierCount = inliers.size();

    if (inliers.size() < config.minInliers()) {
      stableSinceSeconds = null;
      state = State.COLLECTING;
      return snapshot();
    }

    // Média de translação e RMS radial
    double sumX = 0.0;
    double sumY = 0.0;
    double sumZ = 0.0;
    List<Rotation3d> rotations = new ArrayList<>(inliers.size());
    for (CameraWorldObservation inlier : inliers) {
      Translation3d t = inlier.cameraPoseInWorld().getTranslation();
      sumX += t.getX();
      sumY += t.getY();
      sumZ += t.getZ();
      rotations.add(inlier.cameraPoseInWorld().getRotation());
    }
    int n = inliers.size();
    Translation3d meanTrans = new Translation3d(sumX / n, sumY / n, sumZ / n);

    double sqDistSum = 0.0;
    for (CameraWorldObservation inlier : inliers) {
      double d = inlier.cameraPoseInWorld().getTranslation().getDistance(meanTrans);
      sqDistSum += d * d;
    }
    lastPosStdMeters = Math.sqrt(sqDistSum / n);

    QuaternionAverager.RotationStats rotStats = QuaternionAverager.average(rotations);
    lastRotStdRadians = rotStats.rmsAngularErrorRadians();
    currentMeanPose = new Pose3d(meanTrans, rotStats.mean());

    boolean withinThresholds =
        lastPosStdMeters <= config.maxPosStdMeters()
            && Units.radiansToDegrees(lastRotStdRadians) <= config.maxRotStdDegrees();

    if (withinThresholds) {
      if (stableSinceSeconds == null) {
        stableSinceSeconds = obs.timestampSeconds();
      }
      double held = obs.timestampSeconds() - stableSinceSeconds;
      if (held >= config.requiredHoldSeconds()) {
        state = State.LOCKED;
      } else {
        state = State.STABILIZING;
      }
    } else {
      stableSinceSeconds = null;
      state = State.COLLECTING;
    }

    return snapshot();
  }

  public boolean isLocked() {
    return state == State.LOCKED;
  }

  public Optional<PoseCapture> buildLockedCapture(DockPoseSpec dockPose, Pose3d robotPoseInWorld) {
    if (state != State.LOCKED) {
      return Optional.empty();
    }
    return Optional.of(new PoseCapture(
        dockPose,
        robotPoseInWorld,
        currentMeanPose,
        lastPosStdMeters,
        lastRotStdRadians,
        lastInlierCount,
        lastSourceMode));
  }

  public StatusSnapshot snapshot() {
    double progress = 0.0;
    if (state == State.LOCKED) {
      progress = 1.0;
    } else if (state == State.STABILIZING && stableSinceSeconds != null) {
      progress = Math.min(1.0, Math.max(0.0,
          (lastTimestampSeconds - stableSinceSeconds) / config.requiredHoldSeconds()));
    }
    return new StatusSnapshot(
        camera,
        state,
        window.size(),
        lastInlierCount,
        lastTagCount,
        lastPosStdMeters,
        Units.radiansToDegrees(lastRotStdRadians),
        progress,
        currentMeanPose);
  }
}