package frc.stasis.server.session;

import frc.stasis.core.export.JavaConstantsGenerator;
import frc.stasis.core.filter.StasisConvergenceMonitor;
import frc.stasis.core.geometry.DockOriginCalculator;
import frc.stasis.core.model.ArenaProfile;
import frc.stasis.core.model.CadPrior;
import frc.stasis.core.model.CalibrationResult;
import frc.stasis.core.model.CameraSlot;
import frc.stasis.core.model.CameraWorldObservation;
import frc.stasis.core.model.DockPoseSpec;
import frc.stasis.core.model.PoseCapture;
import frc.stasis.core.model.RobotProfile;
import frc.stasis.core.model.VisionSourceMode;
import frc.stasis.core.solver.CalibrationValidator;
import frc.stasis.core.solver.MultiPoseSolver;
import frc.stasis.server.vision.LimelightHttpClient;
import frc.stasis.server.vision.VisionBackend;
import java.io.IOException;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.EnumMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.Set;
import org.wpilib.math.geometry.Pose3d;

/**
 * Orquestrador completo da sessão Stasis (Multi-Pose 2C + Modo Stasis 3C + Travas 8B/8C + Export 5C).
 * Projetado para receber chamadas de tick a 50 Hz e comandos REST da Web UI (Sprint 4).
 */
public final class CalibrationSession {
  private static final double[] ZERO_CAMERA_POSE = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

  public enum Phase {
    IDLE,
    CAPTURING_POSE,
    SOLVED,
    CROSS_VALIDATING,
    READY_TO_EXPORT
  }

  public record SessionSnapshot(
      Phase phase,
      boolean ntConnected,
      String arenaName,
      VisionSourceMode sourceMode,
      DockPoseSpec activeDockPose,
      Map<CameraSlot, StasisConvergenceMonitor.StatusSnapshot> liveMonitors,
      Map<CameraSlot, Integer> capturedPoseCounts,
      Map<CameraSlot, CalibrationResult> solvedResults,
      CalibrationValidator.CrossValidationReport crossValidationReport,
      boolean exportUnlocked) {}

  private final RobotProfile robotProfile;
  private final VisionBackend vision;
  private final LimelightHttpClient httpClient;
  private final CalibrationValidator validator;
  private final StasisConvergenceMonitor.Config monitorConfig;
  private final Map<CameraSlot, RobotProfile.CameraConfig> cameraConfigs;

  private Phase phase = Phase.IDLE;
  private ArenaProfile activeArena;
  private VisionSourceMode sourceMode = VisionSourceMode.MEGATAG1_FMAP;
  private List<CameraSlot> selectedCameras = List.of();
  private DockPoseSpec activeDockPose;
  private Pose3d activeRobotPoseInWorld = Pose3d.ZERO;

  private final Map<CameraSlot, StasisConvergenceMonitor> monitors = new EnumMap<>(CameraSlot.class);
  private final Map<CameraSlot, List<PoseCapture>> capturesByCamera = new EnumMap<>(CameraSlot.class);
  private final Map<CameraSlot, CalibrationResult> solvedResults = new EnumMap<>(CameraSlot.class);
  private CalibrationValidator.CrossValidationReport crossValReport = null;

  public CalibrationSession(
      RobotProfile robotProfile,
      ArenaProfile initialArena,
      VisionBackend vision,
      LimelightHttpClient httpClient,
      CalibrationValidator.Policy validatorPolicy,
      StasisConvergenceMonitor.Config monitorConfig) {
    this.robotProfile = robotProfile;
    this.activeArena = initialArena;
    this.vision = vision;
    this.httpClient = httpClient;
    this.validator = new CalibrationValidator(validatorPolicy);
    this.monitorConfig = monitorConfig;
    this.cameraConfigs = robotProfile.camerasBySlot();
    this.selectedCameras = robotProfile.cameras().stream().map(RobotProfile.CameraConfig::slot).toList();
    this.vision.publishArenaTagsTelemetry(initialArena);
  }

  /** Configura arena, modo de leitura e câmeras ativas, limpando a sessão anterior. */
  public synchronized void configure(
      ArenaProfile arena,
      VisionSourceMode mode,
      List<CameraSlot> cameras) {
    this.activeArena = arena;
    this.sourceMode = mode;
    this.selectedCameras = List.copyOf(cameras);
    this.phase = Phase.IDLE;
    this.activeDockPose = null;
    this.monitors.clear();
    this.capturesByCamera.clear();
    this.solvedResults.clear();
    this.crossValReport = null;
    for (CameraSlot cam : selectedCameras) {
      capturesByCamera.put(cam, new ArrayList<>());
    }
    vision.publishArenaTagsTelemetry(arena);
  }

  /** Faz upload do .fmap da arena ativa para todas as câmeras selecionadas. */
  public synchronized List<LimelightHttpClient.UploadReport> syncFieldMapsToCameras() {
    var reports = new ArrayList<LimelightHttpClient.UploadReport>();
    for (CameraSlot slot : selectedCameras) {
      RobotProfile.CameraConfig cfg = cameraConfigs.get(slot);
      if (cfg != null) {
        reports.add(httpClient.uploadFieldMap(
            cfg.host(), activeArena, robotProfile.calibrationPipelineIndex()));
      }
    }
    return reports;
  }

  /**
   * Inicia uma captura de estacionamento: coloca as câmeras na pipeline de calibração,
   * zera o offset camerapose_robotspace_set e dispara o Modo Stasis (3C).
   */
  public synchronized void startPoseCapture(DockPoseSpec dockPose, Set<CameraSlot> camerasInView) {
    this.activeDockPose = dockPose;
    this.activeRobotPoseInWorld = DockOriginCalculator.computeRobotPose3d(
        activeArena.jig(), robotProfile.geometry(), dockPose);
    this.phase = Phase.CAPTURING_POSE;
    this.solvedResults.clear();
    this.crossValReport = null;
    this.monitors.clear();

    vision.publishExpectedRobotPose(activeRobotPoseInWorld);

    for (CameraSlot slot : camerasInView) {
      if (!selectedCameras.contains(slot)) {
        continue;
      }
      vision.setPipeline(slot, robotProfile.calibrationPipelineIndex());
      vision.setCameraPoseRobotSpace(slot, ZERO_CAMERA_POSE);
      monitors.put(slot, new StasisConvergenceMonitor(slot, monitorConfig));
    }
  }

  /**
   * Chamado periodicamente (ex: 50 Hz) para alimentar os monitores de convergência ativos.
   */
  public synchronized void tick() {
    if (phase != Phase.CAPTURING_POSE && phase != Phase.CROSS_VALIDATING) {
      return;
    }

    for (var entry : monitors.entrySet()) {
      CameraSlot cam = entry.getKey();
      StasisConvergenceMonitor monitor = entry.getValue();
      if (monitor.isLocked()) {
        continue;
      }

      Optional<CameraWorldObservation> obsOpt = vision.readObservation(cam, activeArena, sourceMode);
      if (obsOpt.isEmpty()) {
        continue;
      }

      CameraWorldObservation obs = obsOpt.get();
      monitor.update(obs);
      String subTopic = (phase == Phase.CAPTURING_POSE) ? "ObservedWorldPose" : "CrossValRobotPose";
      vision.publishCameraPoseTelemetry(cam, subTopic, obs.cameraPoseInWorld());
    }

    // Na validação cruzada (8C), avalia automaticamente assim que todas as câmeras travarem
    if (phase == Phase.CROSS_VALIDATING && !monitors.isEmpty() && allActiveMonitorsLocked()) {
      finalizeCrossValidation();
    }
  }

  /** Salva todas as câmeras travadas (LOCKED) da pose atual na sessão Multi-Pose. */
  public synchronized List<CameraSlot> commitLockedPoseCaptures() {
    if (phase != Phase.CAPTURING_POSE) {
      throw new IllegalStateException("Não há captura de pose ativa para confirmar.");
    }
    var committed = new ArrayList<CameraSlot>();
    for (var entry : monitors.entrySet()) {
      CameraSlot cam = entry.getKey();
      Optional<PoseCapture> capOpt = entry.getValue()
          .buildLockedCapture(activeDockPose, activeRobotPoseInWorld);
      if (capOpt.isPresent()) {
        capturesByCamera.computeIfAbsent(cam, k -> new ArrayList<>()).add(capOpt.get());
        committed.add(cam);
      }
    }
    phase = Phase.IDLE;
    return committed;
  }

  /** Executa o MultiPoseSolver (2C) e valida cada câmera contra o CAD Prior (8B). */
  public synchronized Map<CameraSlot, CalibrationResult> solveAll() {
    solvedResults.clear();
    crossValReport = null;

    for (CameraSlot cam : selectedCameras) {
      List<PoseCapture> caps = capturesByCamera.getOrDefault(cam, List.of());
      if (caps.isEmpty()) {
        continue;
      }
      MultiPoseSolver.SolverOutput solved = MultiPoseSolver.solve(caps);
      CadPrior cadPrior = cameraConfigs.containsKey(cam) ? cameraConfigs.get(cam).cadPrior() : null;
      CalibrationResult result = validator.validateCamera(cam, solved, cadPrior, caps.size());
      solvedResults.put(cam, result);
    }

    phase = Phase.SOLVED;
    return Map.copyOf(solvedResults);
  }

  /**
   * Inicia a Validação Cruzada ao vivo (8C): aplica os offsets recém-calculados nas Limelights
   * e confere se todas estimam o robô na pose conhecida do gabarito e concordam entre si.
   */
  public synchronized void startCrossValidation(DockPoseSpec validationDockPose, Set<CameraSlot> camerasToCheck) {
    if (solvedResults.isEmpty()) {
      throw new IllegalStateException("Execute solveAll() antes de iniciar a validação cruzada 8C.");
    }

    this.activeDockPose = validationDockPose;
    this.activeRobotPoseInWorld = DockOriginCalculator.computeRobotPose3d(
        activeArena.jig(), robotProfile.geometry(), validationDockPose);
    this.crossValReport = null;
    this.monitors.clear();
    this.phase = Phase.CROSS_VALIDATING;

    vision.publishExpectedRobotPose(activeRobotPoseInWorld);

    for (CameraSlot cam : camerasToCheck) {
      CalibrationResult res = solvedResults.get(cam);
      if (res == null) {
        continue;
      }
      vision.setPipeline(cam, robotProfile.calibrationPipelineIndex());
      vision.setCameraPoseRobotSpace(cam, res.limelightPoseSet());
      monitors.put(cam, new StasisConvergenceMonitor(cam, monitorConfig));
    }
  }

  private void finalizeCrossValidation() {
    Map<CameraSlot, Pose3d> observedRobotPoses = new EnumMap<>(CameraSlot.class);
    for (var entry : monitors.entrySet()) {
      CameraSlot cam = entry.getKey();
      entry.getValue().buildLockedCapture(activeDockPose, activeRobotPoseInWorld)
          .ifPresent(cap -> observedRobotPoses.put(cam, cap.meanCameraPoseInWorld()));
    }

    this.crossValReport = validator.validateCrossCameraAgreement(
        activeRobotPoseInWorld, observedRobotPoses);

    boolean allCamerasApproved = !solvedResults.isEmpty()
        && solvedResults.values().stream().allMatch(CalibrationResult::approved);

    this.phase = (allCamerasApproved && crossValReport.passed())
        ? Phase.READY_TO_EXPORT
        : Phase.SOLVED;
  }

  /**
   * Gera e grava StasisConstants.java (5C) e restaura a pipeline de competição nas Limelights.
   */
  public synchronized String exportJavaConstants(Path outputPathOverride) throws IOException {
    if (!isExportUnlocked()) {
      throw new IllegalStateException(
          "Exportação bloqueada: todas as câmeras precisam passar em 8B e na Validação Cruzada 8C.");
    }

    List<CalibrationResult> ordered = selectedCameras.stream()
        .map(solvedResults::get)
        .filter(r -> r != null)
        .toList();

    Path target = outputPathOverride != null
        ? outputPathOverride
        : Path.of(robotProfile.generatedJavaOutputPath());

    JavaConstantsGenerator.writeSourceFile(
        target, robotProfile.generatedJavaPackage(), activeArena, ordered);

    restoreCompetitionState();
    return JavaConstantsGenerator.generateSource(
        robotProfile.generatedJavaPackage(), activeArena, ordered);
  }

  /** Restaura a pipeline de competição mantendo os offsets finais calibrados nas câmeras. */
  public synchronized void restoreCompetitionState() {
    for (CameraSlot cam : selectedCameras) {
      CalibrationResult res = solvedResults.get(cam);
      if (res != null && res.approved()) {
        vision.setCameraPoseRobotSpace(cam, res.limelightPoseSet());
      }
      vision.setPipeline(cam, robotProfile.competitionPipelineIndex());
    }
  }

  public synchronized boolean isExportUnlocked() {
    return phase == Phase.READY_TO_EXPORT
        && crossValReport != null
        && crossValReport.passed()
        && !solvedResults.isEmpty()
        && solvedResults.values().stream().allMatch(CalibrationResult::approved);
  }

  public synchronized boolean allActiveMonitorsLocked() {
    return !monitors.isEmpty()
        && monitors.values().stream().allMatch(StasisConvergenceMonitor::isLocked);
  }

  public synchronized SessionSnapshot snapshot() {
    Map<CameraSlot, StasisConvergenceMonitor.StatusSnapshot> monitorSnaps = new LinkedHashMap<>();
    for (var entry : monitors.entrySet()) {
      monitorSnaps.put(entry.getKey(), entry.getValue().snapshot());
    }
    Map<CameraSlot, Integer> counts = new LinkedHashMap<>();
    for (CameraSlot cam : selectedCameras) {
      counts.put(cam, capturesByCamera.getOrDefault(cam, List.of()).size());
    }
    return new SessionSnapshot(
        phase,
        vision.isConnected(),
        activeArena.name(),
        sourceMode,
        activeDockPose,
        monitorSnaps,
        counts,
        Map.copyOf(solvedResults),
        crossValReport,
        isExportUnlocked());
  }
}