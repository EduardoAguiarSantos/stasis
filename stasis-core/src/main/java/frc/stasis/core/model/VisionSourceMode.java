package frc.stasis.core.model;

public enum VisionSourceMode {
  /** Primário: MegaTag1 usando o .fmap da arena na pipeline de calibração. */
  MEGATAG1_FMAP,
  /** Emergência: reconstrução local no Java usando poses cruas das AprilTags. */
  RAW_TAGS_EMERGENCY
}