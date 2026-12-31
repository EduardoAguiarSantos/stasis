package frc.stasis.core.io;

import com.fasterxml.jackson.databind.ObjectMapper;
import frc.stasis.core.model.ArenaProfile;
import frc.stasis.core.model.CadPrior;
import frc.stasis.core.model.CameraSlot;
import frc.stasis.core.model.DockingJigSpec;
import frc.stasis.core.model.RobotGeometry;
import frc.stasis.core.model.RobotProfile;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.stream.Stream;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.Units;

/**
 * Carrega robot-profile.json e os perfis de arena (config/arenas/*.json) convertendo graus/metros
 * amigáveis para os tipos nativos WPILib 2027 (NWU).
 */
public final class ConfigLoader {
  private static final ObjectMapper MAPPER = new ObjectMapper();

  private ConfigLoader() {}

  // --- DTOs JSON ---

  private record Pose2dDto(double xMeters, double yMeters, double yawDeg) {
    Pose2d toWpilib() {
      return new Pose2d(xMeters, yMeters, Rotation2d.fromDegrees(yawDeg));
    }
  }

  private record Pose3dDto(
      double xMeters,
      double yMeters,
      double zMeters,
      double rollDeg,
      double pitchDeg,
      double yawDeg) {
    Pose3d toPose3d() {
      return new Pose3d(
          new Translation3d(xMeters, yMeters, zMeters),
          new Rotation3d(
              Units.degreesToRadians(rollDeg),
              Units.degreesToRadians(pitchDeg),
              Units.degreesToRadians(yawDeg)));
    }

    Transform3d toTransform3d() {
      return new Transform3d(
          new Translation3d(xMeters, yMeters, zMeters),
          new Rotation3d(
              Units.degreesToRadians(rollDeg),
              Units.degreesToRadians(pitchDeg),
              Units.degreesToRadians(yawDeg)));
    }
  }

  private record CadPriorDto(
      Pose3dDto nominalRobotToCameraNwu,
      double maxPositionDeltaMeters,
      double maxRotationDeltaDegrees) {
    CadPrior toModel() {
      return new CadPrior(
          nominalRobotToCameraNwu.toTransform3d(),
          maxPositionDeltaMeters,
          maxRotationDeltaDegrees);
    }
  }

  private record CameraConfigDto(String slot, String host, CadPriorDto cadPrior) {
    RobotProfile.CameraConfig toModel() {
      return new RobotProfile.CameraConfig(
          CameraSlot.valueOf(slot),
          host,
          cadPrior != null ? cadPrior.toModel() : null);
    }
  }

  private record RobotGeometryDto(
      double frameLengthMeters,
      double frameWidthMeters,
      double bumperThicknessMeters) {
    RobotGeometry toModel() {
      return new RobotGeometry(frameLengthMeters, frameWidthMeters, bumperThicknessMeters);
    }
  }

  private record RobotProfileDto(
      String robotName,
      int teamNumber,
      int calibrationPipelineIndex,
      int competitionPipelineIndex,
      String generatedJavaPackage,
      String generatedJavaOutputPath,
      RobotGeometryDto geometry,
      List<CameraConfigDto> cameras) {}

  private record JigDto(String id, Pose2dDto cornerPoseInWorld) {}

  private record TagDto(int id, Pose3dDto poseInArena, Double sizeMillimetersOverride) {}

  private record ArenaProfileDto(
      String name,
      String version,
      String tagFamily,
      double defaultTagSizeMillimeters,
      JigDto jig,
      List<TagDto> tags) {}

  // --- API Pública ---

  public static RobotProfile loadRobotProfile(Path jsonPath) throws IOException {
    RobotProfileDto dto = MAPPER.readValue(Files.readString(jsonPath), RobotProfileDto.class);
    var cameras = dto.cameras().stream().map(CameraConfigDto::toModel).toList();
    return new RobotProfile(
        dto.robotName(),
        dto.teamNumber(),
        dto.calibrationPipelineIndex(),
        dto.competitionPipelineIndex(),
        dto.generatedJavaPackage(),
        dto.generatedJavaOutputPath(),
        dto.geometry().toModel(),
        cameras);
  }

  public static ArenaProfile loadArenaProfile(Path jsonPath) throws IOException {
    ArenaProfileDto dto = MAPPER.readValue(Files.readString(jsonPath), ArenaProfileDto.class);
    DockingJigSpec jig = new DockingJigSpec(dto.jig().id(), dto.jig().cornerPoseInWorld().toWpilib());
    var tags = dto.tags().stream()
        .map(t -> new ArenaProfile.TagSpec(t.id(), t.poseInArena().toPose3d(), t.sizeMillimetersOverride()))
        .toList();

    return new ArenaProfile(
        dto.name(),
        dto.version(),
        dto.tagFamily(),
        dto.defaultTagSizeMillimeters(),
        jig,
        tags);
  }

  public static List<ArenaProfile> loadAllArenas(Path arenasDirectory) throws IOException {
    var result = new ArrayList<ArenaProfile>();
    if (!Files.isDirectory(arenasDirectory)) {
      return result;
    }
    try (Stream<Path> files = Files.list(arenasDirectory)) {
      var jsonFiles = files
          .filter(p -> p.getFileName().toString().endsWith(".json"))
          .sorted()
          .toList();
      for (Path p : jsonFiles) {
        result.add(loadArenaProfile(p));
      }
    }
    return result;
  }
}