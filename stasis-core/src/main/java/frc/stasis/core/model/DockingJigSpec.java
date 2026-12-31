package frc.stasis.core.model;

import org.wpilib.math.geometry.Pose2d;

/**
 * Define o esquadro físico (L-bracket) fixado na arena Stasis.
 *
 * <p>Convenção do esquadro: {@code cornerPoseInWorld} aponta para o canto interno onde o robô
 * encosta. As duas paredes do esquadro seguem os eixos +X e +Y locais desse frame, de modo que o
 * robô estacionado fica sempre inteiramente contido no primeiro quadrante (x >= 0, y >= 0) local.
 */
public record DockingJigSpec(
  String id,
  Pose2d cornerPoseInWorld) {}