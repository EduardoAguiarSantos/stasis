package frc.stasis.server;

import frc.stasis.core.filter.StasisConvergenceMonitor;
import frc.stasis.core.io.ConfigLoader;
import frc.stasis.core.model.ArenaProfile;
import frc.stasis.core.model.CameraSlot;
import frc.stasis.core.model.RobotProfile;
import frc.stasis.core.solver.CalibrationValidator;
import frc.stasis.server.session.CalibrationSession;
import frc.stasis.server.vision.LimelightHttpClient;
import frc.stasis.server.vision.Nt4VisionClient;
import frc.stasis.server.vision.SimVisionBackend;
import frc.stasis.server.vision.VisionBackend;
import frc.stasis.server.web.StasisWebController;
import io.javalin.Javalin;
import io.javalin.http.staticfiles.Location;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.TimeUnit;

/**
 * Ponto de entrada do servidor Stasis (porta padrão 5808).
 *
 * <p>Opções CLI suportadas:
 * <ul>
 *   <li>{@code --sim}: inicia em modo simulado (sem precisar de roboRIO ou Limelight).</li>
 *   <li>{@code --port=5808}: altera a porta HTTP da Web UI.</li>
 *   <li>{@code --config=/caminho/para/config}: define o diretório de configurações JSON.</li>
 *   <li>{@code --nt-server=127.0.0.1}: sobrescreve o endereço do servidor NetworkTables 4.</li>
 * </ul>
 */
public final class StasisServerMain {
  private static final int DEFAULT_PORT = 5808;

  private StasisServerMain() {}

  public static void main(String[] args) throws IOException {
    boolean simMode = false;
    int port = DEFAULT_PORT;
    String configArg = null;
    String ntServerOverride = null;

    for (String arg : args) {
      if (arg.equals("--sim")) {
        simMode = true;
      } else if (arg.startsWith("--port=")) {
        port = Integer.parseInt(arg.substring("--port=".length()));
      } else if (arg.startsWith("--config=")) {
        configArg = arg.substring("--config=".length());
      } else if (arg.startsWith("--nt-server=")) {
        ntServerOverride = arg.substring("--nt-server=".length());
      }
    }

    Path configDir = resolveConfigDir(configArg);
    RobotProfile robotProfile = ConfigLoader.loadRobotProfile(configDir.resolve("robot-profile.json"));
    List<ArenaProfile> arenas = ConfigLoader.loadAllArenas(configDir.resolve("arenas"));
    if (arenas.isEmpty()) {
      throw new IllegalStateException(
          "Nenhum perfil de arena encontrado em " + configDir.resolve("arenas"));
    }

    List<CameraSlot> cameraSlots = robotProfile.cameras().stream()
        .map(RobotProfile.CameraConfig::slot)
        .toList();

    VisionBackend backend = simMode
        ? new SimVisionBackend(robotProfile)
        : new Nt4VisionClient(robotProfile.teamNumber(), ntServerOverride, cameraSlots);

    CalibrationSession session = new CalibrationSession(
        robotProfile,
        arenas.get(0),
        backend,
        new LimelightHttpClient(),
        CalibrationValidator.Policy.defaults(),
        StasisConvergenceMonitor.Config.defaults());

    ScheduledExecutorService scheduler = Executors.newSingleThreadScheduledExecutor(r -> {
      Thread t = new Thread(r, "stasis-50hz-loop");
      t.setDaemon(true);
      return t;
    });
    scheduler.scheduleAtFixedRate(() -> {
      try {
        session.tick();
      } catch (Exception e) {
        System.err.println("[Stasis] Erro no loop de 50 Hz: " + e.getMessage());
      }
    }, 0, 20, TimeUnit.MILLISECONDS);

    Javalin app = Javalin.create(cfg -> {
      cfg.staticFiles.add("/public", Location.CLASSPATH);
      cfg.showJavalinBanner = false;
    });

    new StasisWebController(robotProfile, arenas, session, simMode).registerRoutes(app);

    Runtime.getRuntime().addShutdownHook(new Thread(() -> {
      scheduler.shutdownNow();
      app.stop();
      backend.close();
    }));

    app.start(port);
    System.out.println("===================================================");
    System.out.println(" STASIS ativo em http://localhost:" + port);
    System.out.println(" Robô: " + robotProfile.robotName()
        + " | Modo: " + (simMode ? "SIMULAÇÃO (--sim)" : "REAL (NT4 Team " + robotProfile.teamNumber() + ")"));
    System.out.println(" Config dir: " + configDir.toAbsolutePath().normalize());
    System.out.println("===================================================");
  }

  private static Path resolveConfigDir(String customArg) {
    if (customArg != null && !customArg.isBlank()) {
      return Path.of(customArg);
    }
    Path local = Path.of("config");
    if (Files.isDirectory(local)) {
      return local;
    }
    Path parent = Path.of("../config");
    if (Files.isDirectory(parent)) {
      return parent;
    }
    throw new IllegalStateException(
        "Pasta config/ não encontrada. Passe --config=/caminho/para/stasis/config.");
  }
}