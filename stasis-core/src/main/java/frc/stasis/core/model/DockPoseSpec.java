package frc.stasis.core.model;

import org.wpilib.math.geometry.Rotation2d;

/**
 * Uma posição de estacionamento discreta dentro da sessão Multi-Pose (2C).
 *
 * @param label Rótulo humano para a Web UI (ex: "Pose 1 - Frente 0°").
 * @param robotHeadingRelativeToJig Orientação do eixo +X do robô em relação ao +X do esquadro.
 * @param withBumpers Indica se o robô está encostado no esquadro com ou sem bumpers.
 */
public record DockPoseSpec(
    String label,
    Rotation2d robotHeadingRelativeToJig,
    boolean withBumpers) {}