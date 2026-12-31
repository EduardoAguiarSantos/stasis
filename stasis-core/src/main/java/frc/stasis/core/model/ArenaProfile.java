package frc.stasis.core.model;

import java.util.List;
import org.wpilib.math.geometry.Pose3d;

/**
 * Perfil completo de uma arena Stasis (ex: oficina-360 ou painel-pit).
 * Todas as poses das tags e do esquadro são medidas no mesmo referencial NWU da arena.
 */
public record ArenaProfile(
    String name,
    String version,
    String tagFamily,
    double defaultTagSizeMillimeters,
    DockingJigSpec jig,
    List<TagSpec> tags) {

  /**
   * Especificação de uma AprilTag na arena.
   *
   * @param id ID numérico da tag (família 36h11).
   * @param poseInArena Pose 3D no referencial da arena (+X aponta saindo da face da tag, +Z para cima).
   * @param sizeMillimetersOverride Opcional: sobrescreve o tamanho padrão caso a tag tenha tamanho distinto.
   */
  public record TagSpec(
      int id,
      Pose3d poseInArena,
      Double sizeMillimetersOverride) {

    public double effectiveSizeMillimeters(double defaultSizeMm) {
      return sizeMillimetersOverride != null ? sizeMillimetersOverride : defaultSizeMm;
    }
  }
}