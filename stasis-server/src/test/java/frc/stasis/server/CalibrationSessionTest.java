package frc.stasis.server;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.stasis.core.filter.OutlierRejector;
import frc.stasis.core.filter.StasisConvergenceMonitor;
import frc.stasis.core.geometry.DockOriginCalculator;
import frc.stasis.core.geometry.LimelightAxisConverter;
import frc.stasis.core.model.ArenaProfile;
import frc.stasis.core.model.CadPrior;
import frc.stasis.core.model.CameraSlot;
import frc.stasis.core.model.CameraWorldObservation;
import frc.stasis.core.model.DockPoseSpec;
import frc.stasis.core.model.DockingJigSpec;
import frc.stasis.core.model.RobotGeometry;
import frc.stasis.core.model.RobotProfile;
import frc.stasis.core.model.VisionSourceMode;
import frc.stasis.core.solver.CalibrationValidator;
import frc.stasis.server.session.CalibrationSession;
import frc.stasis.server.vision.LimelightHttpClient;
import frc.stasis.server.vision.VisionBackend;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.EnumMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.Set;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.Units;

class CalibrationSessionTest {

  /** Backend simulado que emula o comportamento real da Limelight com camerapose_robotspace_set. */
  private static final class SimulatedLimelightBackend implements VisionBackend {
    private final Map<CameraSlot, Transform3d> trueRobotToCam;
    private final Map<CameraSlot, Transform3d> configuredOffset = new EnumMap<>(CameraSlot.class);
    private final Map<CameraSlot, Integer> activePipeline = new EnumMap<>(CameraSlot.class);
    private Pose3d currentTrueRobotPose = Pose3d.ZERO;
    private double simTimeSeconds = 0.0;

    SimulatedLimelightBackend(Map<CameraSlot, Transform3d> trueRobotToCam) {
      this.trueRobotToCam = trueRobotToCam;
    }

    void setTrueRobotPose(Pose3d pose) {
      this.currentTrueRobotPose = pose;
    }

    int pipelineOf(CameraSlot slot) {
      return activePipeline.getOrDefault(slot, -1);
    }

    @Override
    public boolean isConnected() {
      return true;
    }

    @Override
    public void setPipeline(CameraSlot camera, int pipelineIndex) {
      activePipeline.put(camera, pipelineIndex);
    }

    @Override
    public void setCameraPoseRobotSpace(CameraSlot camera, double[] limelightPoseSet) {
      configuredOffset.put(camera, LimelightAxisConverter.fromLimelightRobotSpaceArray(limelightPoseSet));
    }

    @Override
    public Optional<CameraWorldObservation> readObservation(
        CameraSlot camera, ArenaProfile arena, VisionSourceMode mode) {
      simTimeSeconds += 0.02;
      Transform3d trueCam = trueRobotToCam.get(camera);
      Transform3d appliedOffset = configuredOffset.getOrDefault(camera, Transform3d.ZERO);

      // Como a Limelight calcula botpose = ^W T_C * (offset_configurado)^(-1):
      // Se offset = 0 -> devolve ^W T_C; se offset = ^R T_C -> devolve ^W T_R!
      Pose3d camInWorld = currentTrueRobotPose.transformBy(trueCam);
      Pose3d reportedBotpose = camInWorld.transformBy(appliedOffset.inverse());

      return Optional.of(new CameraWorldObservation(
          camera, simTimeSeconds, reportedBotpose, 2, 0.04, 1.5, mode));
    }

    @Override public void publishArenaTagsTelemetry(ArenaProfile arena) {}
    @Override public void publishExpectedRobotPose(Pose3d robotPoseInWorld) {}
    @Override public void publishCameraPoseTelemetry(CameraSlot camera, String subTopic, Pose3d poseInWorld) {}
    @Override public void close() {}
  }

  @Test
  void fullMultiPoseSessionValidates8BAnd8CAndExportsJavaConstants(@TempDir Path tempDir) throws IOException {
    Transform3d trueFl = new Transform3d(
        new Translation3d(0.286, 0.192, 0.412),
        new Rotation3d(0.0, Units.degreesToRadians(-18.2), Units.degreesToRadians(14.7)));
    Transform3d trueFr = new Transform3d(
        new Translation3d(0.284, -0.189, 0.409),
        new Rotation3d(0.0, Units.degreesToRadians(-17.8), Units.degreesToRadians(-15.3)));

    RobotGeometry geometry = new RobotGeometry(0.74, 0.74, 0.085);
    RobotProfile robotProfile = new RobotProfile(
        "SimBot2027", 9999, 9, 0, "frc.robot.generated",
        tempDir.resolve("StasisConstants.java").toString(),
        geometry,
        List.of(
            new RobotProfile.CameraConfig(CameraSlot.FL, "limelight-fl.local",
                new CadPrior(new Transform3d(new Translation3d(0.285, 0.190, 0.410), trueFl.getRotation()), 0.08, 10.0)),
            new RobotProfile.CameraConfig(CameraSlot.FR, "limelight-fr.local",
                new CadPrior(new Transform3d(new Translation3d(0.285, -0.190, 0.410), trueFr.getRotation()), 0.08, 10.0))));

    ArenaProfile arena = new ArenaProfile(
        "oficina-360", "v1", "apriltag3_36h11_classic", 165.1,
        new DockingJigSpec("esquadro", new Pose2d(1.0, 1.0, Rotation2d.ZERO)),
        List.of());

    var simBackend = new SimulatedLimelightBackend(Map.of(
        CameraSlot.FL, trueFl,
        CameraSlot.FR, trueFr));

    var fastMonitorCfg = new StasisConvergenceMonitor.Config(
        20, 10, 0.002, 0.25, 0.20, OutlierRejector.Config.defaults());

    CalibrationSession session = new CalibrationSession(
        robotProfile, arena, simBackend, new LimelightHttpClient(),
        CalibrationValidator.Policy.defaults(), fastMonitorCfg);

    session.configure(arena, VisionSourceMode.MEGATAG1_FMAP, List.of(CameraSlot.FL, CameraSlot.FR));

    // Pose 1 (0°)
    DockPoseSpec p1 = new DockPoseSpec("Pose 1 (0 deg)", Rotation2d.fromDegrees(0), true);
    simBackend.setTrueRobotPose(DockOriginCalculator.computeRobotPose3d(arena.jig(), geometry, p1));
    session.startPoseCapture(p1, Set.of(CameraSlot.FL, CameraSlot.FR));
    for (int i = 0; i < 60 && !session.allActiveMonitorsLocked(); i++) {
      session.tick();
    }
    assertEquals(2, session.commitLockedPoseCaptures().size());

    // Pose 2 (90°)
    DockPoseSpec p2 = new DockPoseSpec("Pose 2 (90 deg)", Rotation2d.fromDegrees(90), true);
    simBackend.setTrueRobotPose(DockOriginCalculator.computeRobotPose3d(arena.jig(), geometry, p2));
    session.startPoseCapture(p2, Set.of(CameraSlot.FL, CameraSlot.FR));
    for (int i = 0; i < 60 && !session.allActiveMonitorsLocked(); i++) {
      session.tick();
    }
    assertEquals(2, session.commitLockedPoseCaptures().size());

    // Solve (2C + 8B)
    var results = session.solveAll();
    assertTrue(results.get(CameraSlot.FL).approved());
    assertTrue(results.get(CameraSlot.FR).approved());

    // Validação Cruzada (8C) na Pose 2
    session.startCrossValidation(p2, Set.of(CameraSlot.FL, CameraSlot.FR));
    for (int i = 0; i < 60 && !session.isExportUnlocked(); i++) {
      session.tick();
    }
    assertTrue(session.isExportUnlocked(), "Exportação deveria desbloquear após aprovação em 8B e 8C.");

    // Exportação (5C) + restauração da pipeline de competição (0)
    Path outFile = tempDir.resolve("StasisConstants.java");
    session.exportJavaConstants(outFile);
    assertTrue(Files.exists(outFile));
    String generated = Files.readString(outFile);
    assertTrue(generated.contains("LIMELIGHT_FL"));
    assertTrue(generated.contains("LIMELIGHT_FR"));
    assertEquals(0, simBackend.pipelineOf(CameraSlot.FL));
    assertEquals(0, simBackend.pipelineOf(CameraSlot.FR));
  }
}