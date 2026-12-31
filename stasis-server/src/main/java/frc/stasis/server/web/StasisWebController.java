package frc.stasis.server.web;

import frc.stasis.core.export.FmapGenerator;
import frc.stasis.core.filter.StasisConvergenceMonitor;
import frc.stasis.core.model.ArenaProfile;
import frc.stasis.core.model.CalibrationResult;
import frc.stasis.core.model.CameraSlot;
import frc.stasis.core.model.DockPoseSpec;
import frc.stasis.core.model.RobotProfile;
import frc.stasis.core.model.VisionSourceMode;
import frc.stasis.core.solver.CalibrationValidator;
import frc.stasis.server.session.CalibrationSession;
import io.javalin.Javalin;
import io.javalin.http.ContentType;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.stream.Collectors;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.Units;

/**
 * Rotas REST da Web UI do Stasis (6C).
 */
public final class StasisWebController {

  // --- Requests ---

  public record ConfigureRequest(
      String arenaName,
      String sourceMode,
      List<String> cameras) {}

  public record CaptureStartRequest(
      String label,
      double headingDeg,
      boolean withBumpers,
      List<String> cameras) {}

  public record CrossValRequest(
      String label,
      double headingDeg,
      boolean withBumpers,
      List<String> cameras) {}

  public record ExportRequest(String outputPath) {}

  // --- Response DTOs (sem tipos WPILib brutos no Jackson) ---

  public record MetadataDto(
      String robotName,
      int teamNumber,
      boolean simulationMode,
      int calibrationPipeline,
      int competitionPipeline,
      String defaultOutputPath,
      List<String> availableArenas,
      List<String> availableCameras) {}

  public record MonitorDto(
      String camera,
      String ntName,
      String state,
      int rawWindowCount,
      int inlierCount,
      int lastTagCount,
      double posStdMm,
      double rotStdDeg,
      double stabilityProgress) {}

  public record ResultDto(
      String camera,
      String ntName,
      double xMeters,
      double yMeters,
      double zMeters,
      double rollDeg,
      double pitchDeg,
      double yawDeg,
      double[] limelightPoseSet,
      int posesUsed,
      double residualPosMm,
      double residualRotDeg,
      double cadPosDeltaMm,
      double cadRotDeltaDeg,
      List<String> blockingErrors,
      boolean approved) {}

  public record CrossValDto(
      boolean passed,
      double maxGroundTruthPosMm,
      double maxGroundTruthRotDeg,
      double maxInterCameraPosMm,
      double maxInterCameraRotDeg,
      List<String> blockingErrors) {}

  public record StateDto(
      String phase,
      boolean ntConnected,
      boolean simulationMode,
      String arenaName,
      String sourceMode,
      String activeDockLabel,
      List<MonitorDto> liveMonitors,
      Map<String, Integer> capturedPoseCounts,
      List<ResultDto> solvedResults,
      CrossValDto crossValidation,
      boolean exportUnlocked) {}

  private final RobotProfile robotProfile;
  private final Map<String, ArenaProfile> arenasByName;
  private final CalibrationSession session;
  private final boolean simulationMode;

  public StasisWebController(
      RobotProfile robotProfile,
      List<ArenaProfile> arenas,
      CalibrationSession session,
      boolean simulationMode) {
    this.robotProfile = robotProfile;
    this.arenasByName = new LinkedHashMap<>();
    for (ArenaProfile a : arenas) {
      this.arenasByName.put(a.name(), a);
    }
    this.session = session;
    this.simulationMode = simulationMode;
  }

  public void registerRoutes(Javalin app) {
    app.exception(IllegalArgumentException.class, (e, ctx) ->
        ctx.status(400).json(Map.of("error", e.getMessage())));
    app.exception(IllegalStateException.class, (e, ctx) ->
        ctx.status(409).json(Map.of("error", e.getMessage())));

    app.get("/api/meta", ctx -> ctx.json(new MetadataDto(
        robotProfile.robotName(),
        robotProfile.teamNumber(),
        simulationMode,
        robotProfile.calibrationPipelineIndex(),
        robotProfile.competitionPipelineIndex(),
        robotProfile.generatedJavaOutputPath(),
        new ArrayList<>(arenasByName.keySet()),
        robotProfile.cameras().stream().map(c -> c.slot().name()).toList())));

    app.get("/api/state", ctx -> ctx.json(toStateDto(session.snapshot())));

    app.post("/api/session/configure", ctx -> {
      ConfigureRequest req = ctx.bodyAsClass(ConfigureRequest.class);
      ArenaProfile arena = arenasByName.get(req.arenaName());
      if (arena == null) {
        throw new IllegalArgumentException("Arena desconhecida: " + req.arenaName());
      }
      VisionSourceMode mode = VisionSourceMode.valueOf(req.sourceMode());
      List<CameraSlot> cams = parseCameraList(req.cameras());
      if (cams.isEmpty()) {
        throw new IllegalArgumentException("Selecione ao menos uma câmera.");
      }
      session.configure(arena, mode, cams);
      ctx.json(toStateDto(session.snapshot()));
    });

    app.post("/api/session/sync-fmap", ctx -> {
      var reports = session.syncFieldMapsToCameras();
      ctx.json(Map.of("reports", reports));
    });

    app.get("/api/arenas/{name}/fmap", ctx -> {
      String name = ctx.pathParam("name");
      ArenaProfile arena = arenasByName.get(name);
      if (arena == null) {
        ctx.status(404).json(Map.of("error", "Arena não encontrada: " + name));
        return;
      }
      String fmap = FmapGenerator.toFmapJson(arena);
      ctx.header("Content-Disposition", "attachment; filename=\"stasis-" + name + ".fmap\"");
      ctx.contentType(ContentType.APPLICATION_JSON).result(fmap);
    });

    app.post("/api/capture/start", ctx -> {
      CaptureStartRequest req = ctx.bodyAsClass(CaptureStartRequest.class);
      String label = (req.label() == null || req.label().isBlank())
          ? String.format("Pose %.0f deg", req.headingDeg())
          : req.label();
      DockPoseSpec dockPose = new DockPoseSpec(
          label, Rotation2d.fromDegrees(req.headingDeg()), req.withBumpers());
      Set<CameraSlot> cams = Set.copyOf(parseCameraList(req.cameras()));
      session.startPoseCapture(dockPose, cams);
      ctx.json(toStateDto(session.snapshot()));
    });

    app.post("/api/capture/commit", ctx -> {
      List<CameraSlot> committed = session.commitLockedPoseCaptures();
      ctx.json(Map.of(
          "committed", committed.stream().map(Enum::name).toList(),
          "state", toStateDto(session.snapshot())));
    });

    app.post("/api/solve", ctx -> {
      session.solveAll();
      ctx.json(toStateDto(session.snapshot()));
    });

    app.post("/api/cross-validate/start", ctx -> {
      CrossValRequest req = ctx.bodyAsClass(CrossValRequest.class);
      String label = (req.label() == null || req.label().isBlank())
          ? String.format("Validação 8C (%.0f deg)", req.headingDeg())
          : req.label();
      DockPoseSpec dockPose = new DockPoseSpec(
          label, Rotation2d.fromDegrees(req.headingDeg()), req.withBumpers());
      Set<CameraSlot> cams = Set.copyOf(parseCameraList(req.cameras()));
      session.startCrossValidation(dockPose, cams);
      ctx.json(toStateDto(session.snapshot()));
    });

    app.post("/api/export", ctx -> {
      ExportRequest req = ctx.bodyAsClass(ExportRequest.class);
      Path override = (req.outputPath() != null && !req.outputPath().isBlank())
          ? Path.of(req.outputPath())
          : null;
      String generatedCode = session.exportJavaConstants(override);
      ctx.json(Map.of(
          "savedPath", override != null ? override.toString() : robotProfile.generatedJavaOutputPath(),
          "source", generatedCode,
          "state", toStateDto(session.snapshot())));
    });

    app.post("/api/restore-competition", ctx -> {
      session.restoreCompetitionState();
      ctx.json(Map.of("ok", true));
    });
  }

  private List<CameraSlot> parseCameraList(List<String> names) {
    if (names == null || names.isEmpty()) {
      return robotProfile.cameras().stream().map(RobotProfile.CameraConfig::slot).toList();
    }
    return names.stream().map(CameraSlot::valueOf).collect(Collectors.toList());
  }

  private StateDto toStateDto(CalibrationSession.SessionSnapshot snap) {
    var monitors = new ArrayList<MonitorDto>();
    for (StasisConvergenceMonitor.StatusSnapshot m : snap.liveMonitors().values()) {
      monitors.add(new MonitorDto(
          m.camera().name(),
          m.camera().ntName(),
          m.state().name(),
          m.rawWindowCount(),
          m.inlierCount(),
          m.lastTagCount(),
          Double.isFinite(m.posStdMeters()) ? m.posStdMeters() * 1000.0 : -1.0,
          Double.isFinite(m.rotStdDegrees()) ? m.rotStdDegrees() : -1.0,
          m.stabilityProgress()));
    }

    var counts = new LinkedHashMap<String, Integer>();
    for (var entry : snap.capturedPoseCounts().entrySet()) {
      counts.put(entry.getKey().name(), entry.getValue());
    }

    var results = new ArrayList<ResultDto>();
    for (CalibrationResult r : snap.solvedResults().values()) {
      Translation3d t = r.robotToCamera().getTranslation();
      Rotation3d rot = r.robotToCamera().getRotation();
      results.add(new ResultDto(
          r.camera().name(),
          r.camera().ntName(),
          t.getX(),
          t.getY(),
          t.getZ(),
          Units.radiansToDegrees(rot.getX()),
          Units.radiansToDegrees(rot.getY()),
          Units.radiansToDegrees(rot.getZ()),
          r.limelightPoseSet(),
          r.posesUsed(),
          r.maxInterPosePosResidualMeters() * 1000.0,
          r.maxInterPoseRotResidualDegrees(),
          r.cadPosDeltaMeters() * 1000.0,
          r.cadRotDeltaDegrees(),
          r.blockingErrors(),
          r.approved()));
    }

    CrossValDto crossVal = null;
    CalibrationValidator.CrossValidationReport cv = snap.crossValidationReport();
    if (cv != null) {
      crossVal = new CrossValDto(
          cv.passed(),
          cv.maxGroundTruthPosErrMeters() * 1000.0,
          cv.maxGroundTruthRotErrDegrees(),
          cv.maxInterCameraPosDiffMeters() * 1000.0,
          cv.maxInterCameraRotDiffDegrees(),
          cv.blockingErrors());
    }

    return new StateDto(
        snap.phase().name(),
        snap.ntConnected(),
        simulationMode,
        snap.arenaName(),
        snap.sourceMode().name(),
        snap.activeDockPose() != null ? snap.activeDockPose().label() : null,
        monitors,
        counts,
        results,
        crossVal,
        snap.exportUnlocked());
  }
}