package frc.stasis.server.vision;

import frc.stasis.core.export.FmapGenerator;
import frc.stasis.core.model.ArenaProfile;
import java.io.IOException;
import java.net.URI;
import java.net.http.HttpClient;
import java.net.http.HttpRequest;
import java.net.http.HttpResponse;
import java.time.Duration;

/**
 * Cliente HTTP leve para a API REST da Limelight OS (porta 5807):
 * ping de saúde e upload automático do arquivo .fmap da arena Stasis.
 */
public final class LimelightHttpClient {
  private static final int LIMELIGHT_API_PORT = 5807;

  private final HttpClient http;

  public LimelightHttpClient() {
    this.http = HttpClient.newBuilder()
        .connectTimeout(Duration.ofSeconds(2))
        .build();
  }

  public record UploadReport(String host, boolean success, int statusCode, String message) {}

  /** Verifica se a Limelight responde na porta 5807 (/results). */
  public boolean isReachable(String host) {
    try {
      HttpRequest req = HttpRequest.newBuilder()
          .uri(URI.create("http://" + host + ":" + LIMELIGHT_API_PORT + "/results"))
          .timeout(Duration.ofSeconds(2))
          .GET()
          .build();
      HttpResponse<Void> resp = http.send(req, HttpResponse.BodyHandlers.discarding());
      return resp.statusCode() >= 200 && resp.statusCode() < 300;
    } catch (Exception e) {
      return false;
    }
  }

  /**
   * Envia o mapa .fmap da arena para a pipeline de calibração da Limelight via POST /upload-fieldmap.
   */
  public UploadReport uploadFieldMap(String host, ArenaProfile arena, int pipelineIndex) {
    try {
      String fmapJson = FmapGenerator.toFmapJson(arena);
      URI uri = URI.create(
          "http://" + host + ":" + LIMELIGHT_API_PORT + "/upload-fieldmap?index=" + pipelineIndex);

      HttpRequest req = HttpRequest.newBuilder()
          .uri(uri)
          .timeout(Duration.ofSeconds(5))
          .header("Content-Type", "application/json")
          .POST(HttpRequest.BodyPublishers.ofString(fmapJson))
          .build();

      HttpResponse<String> resp = http.send(req, HttpResponse.BodyHandlers.ofString());
      boolean ok = resp.statusCode() >= 200 && resp.statusCode() < 300;
      String msg = ok
          ? "Mapa .fmap aplicado com sucesso na pipeline " + pipelineIndex
          : "HTTP " + resp.statusCode() + ": " + resp.body();
      return new UploadReport(host, ok, resp.statusCode(), msg);
    } catch (IOException e) {
      return new UploadReport(host, false, -1, "Erro de rede: " + e.getMessage());
    } catch (InterruptedException e) {
      Thread.currentThread().interrupt();
      return new UploadReport(host, false, -1, "Upload interrompido.");
    }
  }
}