package frc.stasis.core.export;

import com.fasterxml.jackson.databind.ObjectMapper;
import com.fasterxml.jackson.databind.SerializationFeature;
import frc.stasis.core.model.ArenaProfile;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.Map;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Quaternion;
import org.wpilib.math.geometry.Translation3d;

/**
 * Converte um ArenaProfile do Stasis no arquivo .fmap JSON nativo da Limelight OS.
 */
public final class FmapGenerator {
  private static final ObjectMapper MAPPER = new ObjectMapper()
      .enable(SerializationFeature.INDENT_OUTPUT);

  private FmapGenerator() {}

  public static String toFmapJson(ArenaProfile arena) throws IOException {
    Map<String, Object> root = new LinkedHashMap<>();
    root.put("type", "frc");

    var fiducials = new ArrayList<>();
    for (ArenaProfile.TagSpec tag : arena.tags()) {
      Map<String, Object> entry = new LinkedHashMap<>();
      entry.put("family", arena.tagFamily());
      entry.put("id", tag.id());
      entry.put("size", tag.effectiveSizeMillimeters(arena.defaultTagSizeMillimeters()));
      entry.put("transform", poseToRowMajorMatrix16(tag.poseInArena()));
      entry.put("unique", 1);
      fiducials.add(entry);
    }

    root.put("fiducials", fiducials);
    return MAPPER.writeValueAsString(root);
  }

  public static void writeFmapFile(ArenaProfile arena, Path outputPath) throws IOException {
    if (outputPath.getParent() != null) {
      Files.createDirectories(outputPath.getParent());
    }
    Files.writeString(outputPath, toFmapJson(arena));
  }

  /**
   * Converte Pose3d (NWU) em matriz homogênea 4x4 row-major de 16 doubles (SI / metros).
   * Calculada diretamente do quatérnion unitário para estabilidade total entre versões alpha.
   */
  public static double[] poseToRowMajorMatrix16(Pose3d pose) {
    Quaternion q = pose.getRotation().getQuaternion().normalize();
    double w = q.getW();
    double x = q.getX();
    double y = q.getY();
    double z = q.getZ();

    double r00 = 1.0 - 2.0 * (y * y + z * z);
    double r01 = 2.0 * (x * y - z * w);
    double r02 = 2.0 * (x * z + y * w);

    double r10 = 2.0 * (x * y + z * w);
    double r11 = 1.0 - 2.0 * (x * x + z * z);
    double r12 = 2.0 * (y * z - x * w);

    double r20 = 2.0 * (x * z - y * w);
    double r21 = 2.0 * (y * z + x * w);
    double r22 = 1.0 - 2.0 * (x * x + y * y);

    Translation3d t = pose.getTranslation();

    return new double[] {
      r00, r01, r02, t.getX(),
      r10, r11, r12, t.getY(),
      r20, r21, r22, t.getZ(),
      0.0, 0.0, 0.0, 1.0
    };
  }
}