package frc.stasis.core;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.stasis.core.geometry.QuaternionAverager;
import frc.stasis.core.geometry.RawTagPoseEstimator;
import frc.stasis.core.io.ConfigLoader;
import frc.stasis.core.model.ArenaProfile;
import frc.stasis.core.model.CameraSlot;
import frc.stasis.core.model.CameraWorldObservation;
import frc.stasis.core.model.DockingJigSpec;
import frc.stasis.core.model.RobotProfile;
import frc.stasis.core.model.VisionSourceMode;
import java.io.IOException;
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.Units;

class StasisSprint3CoreTest {
  private static final double EPS = 1e-5;

  @Test
  void rawTagEstimatorRecoversExactCameraPoseInWorldFromMultipleTags() {
    ArenaProfile arena = new ArenaProfile(
        "test-arena", "v1", "apriltag3_36h11_classic", 165.1,
        new DockingJigSpec("jig", Pose2d.ZERO),
        List.of(
            new ArenaProfile.TagSpec(1, new Pose3d(2.0, 0.2, 0.6, new Rotation3d(0, 0, Math.PI)), null),
            new ArenaProfile.TagSpec(2, new Pose3d(2.0, 0.8, 1.0, new Rotation3d(0, 0, Math.PI)), null),
            new ArenaProfile.TagSpec(3, new Pose3d(1.6, 1.4, 0.7, new Rotation3d(0, 0, Units.degreesToRadians(-135))), null)));

    // Pose verdadeira da câmera inclinada em 3D no mundo
    Pose3d trueCamInWorld = new Pose3d(
        new Translation3d(0.62, 0.54, 0.43),
        new Rotation3d(
            Units.degreesToRadians(1.5),
            Units.degreesToRadians(-18.0),
            Units.degreesToRadians(22.0)));

    // Simula o que a Limelight publicaria em targetpose_cameraspace (CV) para cada tag
    var detections = arena.tags().stream()
        .map(tag -> {
          Transform3d trueCamToTagNwu = new Transform3d(trueCamInWorld, tag.poseInArena());
          double[] cvArray = RawTagPoseEstimator.nwuTransformToCameraSpaceCv(trueCamToTagNwu);
          return new RawTagPoseEstimator.RawTagDetection(tag.id(), cvArray, 0.04, 1.5);
        })
        .toList();

    CameraWorldObservation obs = RawTagPoseEstimator.estimateCameraInWorld(
        CameraSlot.FL, 12.34, arena, detections, 0.20).orElseThrow();

    assertEquals(VisionSourceMode.RAW_TAGS_EMERGENCY, obs.sourceMode());
    assertEquals(3, obs.tagCount());
    assertEquals(0.0, obs.cameraPoseInWorld().getTranslation().getDistance(trueCamInWorld.getTranslation()), EPS);
    assertEquals(
        0.0,
        QuaternionAverager.angularDistanceRadians(
            obs.cameraPoseInWorld().getRotation(), trueCamInWorld.getRotation()),
        EPS);
  }

  @Test
  void configLoaderReadsRobotAndArenaProfiles(@TempDir Path tempDir) throws IOException {
    Path robotJson = tempDir.resolve("robot-profile.json");
    java.nio.file.Files.writeString(robotJson, """
        {
          "robotName": "TestBot",
          "teamNumber": 1234,
          "calibrationPipelineIndex": 9,
          "competitionPipelineIndex": 0,
          "generatedJavaPackage": "frc.robot.generated",
          "generatedJavaOutputPath": "StasisConstants.java",
          "geometry": { "frameLengthMeters": 0.75, "frameWidthMeters": 0.70, "bumperThicknessMeters": 0.08 },
          "cameras": [
            {
              "slot": "FL",
              "host": "limelight-fl.local",
              "cadPrior": {
                "nominalRobotToCameraNwu": { "xMeters": 0.3, "yMeters": 0.2, "zMeters": 0.4, "rollDeg": 0, "pitchDeg": -15, "yawDeg": 10 },
                "maxPositionDeltaMeters": 0.08,
                "maxRotationDeltaDegrees": 10.0
              }
            }
          ]
        }
        """);

    RobotProfile robot = ConfigLoader.loadRobotProfile(robotJson);
    assertEquals("TestBot", robot.robotName());
    assertEquals(9, robot.calibrationPipelineIndex());
    assertEquals(1, robot.cameras().size());
    assertEquals(CameraSlot.FL, robot.cameras().get(0).slot());
    assertEquals(0.3, robot.cameras().get(0).cadPrior().nominalRobotToCamera().getX(), EPS);

    Path arenaJson = tempDir.resolve("pit.json");
    java.nio.file.Files.writeString(arenaJson, """
        {
          "name": "pit",
          "version": "v1",
          "tagFamily": "apriltag3_36h11_classic",
          "defaultTagSizeMillimeters": 165.1,
          "jig": { "id": "L1", "cornerPoseInWorld": { "xMeters": 0.5, "yMeters": 0.5, "yawDeg": 0.0 } },
          "tags": [
            { "id": 1, "poseInArena": { "xMeters": 2.0, "yMeters": 0.5, "zMeters": 0.6, "rollDeg": 0, "pitchDeg": 0, "yawDeg": 180 } }
          ]
        }
        """);

    ArenaProfile arena = ConfigLoader.loadArenaProfile(arenaJson);
    assertEquals("pit", arena.name());
    assertEquals(1, arena.tags().size());
    assertTrue(Math.abs(arena.tags().get(0).poseInArena().getRotation().getZ() - Math.PI) < EPS);
  }
}