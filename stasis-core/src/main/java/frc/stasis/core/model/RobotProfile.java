package frc.stasis.core.model;

import java.util.List;
import java.util.Map;

/**
 * Configuração completa do robô carregada de config/robot-profile.json.
 */
public record RobotProfile(
    String robotName,
    int teamNumber,
    int calibrationPipelineIndex,
    int competitionPipelineIndex,
    String generatedJavaPackage,
    String generatedJavaOutputPath,
    RobotGeometry geometry,
    List<CameraConfig> cameras) {

  public record CameraConfig(
      CameraSlot slot,
      String host,
      CadPrior cadPrior) {}

  public Map<CameraSlot, CameraConfig> camerasBySlot() {
    var map = new java.util.EnumMap<CameraSlot, CameraConfig>(CameraSlot.class);
    for (CameraConfig cam : cameras) {
      map.put(cam.slot(), cam);
    }
    return map;
  }
}