package frc.stasis.core.model;

import java.util.Locale;

/**
 * Identificador físico padronizado das Limelights no chassi (7C).
 * Gera automaticamente o nome de tabela NT4 (ex: "limelight-fl") e o nome de constante Java.
 */
public enum CameraSlot {
  FL("limelight-fl"),
  FR("limelight-fr"),
  BL("limelight-bl"),
  BR("limelight-br"),
  FRONT("limelight-front"),
  BACK("limelight-back"),
  LEFT("limelight-left"),
  RIGHT("limelight-right");

  private final String ntName;

  CameraSlot(String ntName) {
    this.ntName = ntName;
  }

  public String ntName() {
    return ntName;
  }

  public String javaConstantName() {
    return "LIMELIGHT_" + name().toUpperCase(Locale.ROOT);
  }
}