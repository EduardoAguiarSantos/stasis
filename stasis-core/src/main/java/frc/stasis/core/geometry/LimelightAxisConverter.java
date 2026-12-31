package frc.stasis.core.geometry;

import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.Units;

/**
 * Conversão estrita entre o sistema interno WPILib NWU (7A) e o formato da Limelight OS.
 *
 * <p>Convenção WPILib NWU:
 * <ul>
 *   <li>+X = Forward, +Y = Left, +Z = Up (metros)</li>
 *   <li>+Roll = inclina lado direito para baixo (regra da mão direita em +X)</li>
 *   <li>+Pitch = nariz para BAIXO (regra da mão direita em +Y)</li>
 *   <li>+Yaw = giro anti-horário / CCW (regra da mão direita em +Z)</li>
 * </ul>
 *
 * <p>Convenção Limelight {@code camerapose_robotspace_set}:
 * {@code [forward, right, up, rollDeg, pitchDeg, yawDeg]}, onde {@code right = -Y} e
 * {@code pitchDeg} positivo aponta a lente para CIMA ({@code -wpilibPitch}).
 */
public final class LimelightAxisConverter {
  private LimelightAxisConverter() {}

  /** Converte ^R T_C (WPILib NWU) para o array de 6 doubles aceito pela Limelight. */
  public static double[] toLimelightRobotSpaceArray(Transform3d robotToCameraNwu) {
    Translation3d t = robotToCameraNwu.getTranslation();
    Rotation3d r = robotToCameraNwu.getRotation();

    double forward = t.getX();
    double right = -t.getY();
    double up = t.getZ();

    double rollDeg = Units.radiansToDegrees(r.getX());
    double pitchDeg = -Units.radiansToDegrees(r.getY());
    double yawDeg = Units.radiansToDegrees(r.getZ());

    return new double[] {forward, right, up, rollDeg, pitchDeg, yawDeg};
  }

  /** Converte o array de 6 doubles da Limelight de volta para ^R T_C em WPILib NWU. */
  public static Transform3d fromLimelightRobotSpaceArray(double[] llArray) {
    if (llArray == null || llArray.length < 6) {
      throw new IllegalArgumentException("Array Limelight deve conter ao menos 6 elementos.");
    }

    Translation3d translation = new Translation3d(llArray[0], -llArray[1], llArray[2]);
    Rotation3d rotation = new Rotation3d(
        Units.degreesToRadians(llArray[3]),
        -Units.degreesToRadians(llArray[4]),
        Units.degreesToRadians(llArray[5]));

    return new Transform3d(translation, rotation);
  }

  /** Converte o array botpose_wpiblue [x, y, z, rollDeg, pitchDeg, yawDeg, ...] para Pose3d NWU. */
  public static Pose3d fromBotPoseWpiBlueArray(double[] botpose) {
    if (botpose == null || botpose.length < 6) {
      throw new IllegalArgumentException("botpose_wpiblue deve conter ao menos 6 elementos.");
    }
    return new Pose3d(
        new Translation3d(botpose[0], botpose[1], botpose[2]),
        new Rotation3d(
            Units.degreesToRadians(botpose[3]),
            Units.degreesToRadians(botpose[4]),
            Units.degreesToRadians(botpose[5])));
  }

  /**
   * Resolve ^R T_C a partir da pose conhecida do robô (^W T_R) e da pose observada da câmera (^W T_C):
   * ^R T_C = (^W T_R)^(-1) * ^W T_C.
   */
  public static Transform3d solveRobotToCamera(Pose3d robotInWorld, Pose3d cameraInWorld) {
    return new Transform3d(robotInWorld, cameraInWorld);
  }
}