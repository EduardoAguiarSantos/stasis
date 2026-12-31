package frc.stasis.core.geometry;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.stasis.core.model.DockPoseSpec;
import frc.stasis.core.model.DockingJigSpec;
import frc.stasis.core.model.RobotGeometry;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.Units;

class StasisGeometryTest {
  private static final double EPS = 1e-6;

  @Test
  void dockOriginCalculatorHandlesRectangularChassisAndBumpersAcrossRotations() {
    // Chassi retangular: 0.80m (X) x 0.60m (Y), bumpers de 0.08m cada lado -> 0.96m x 0.76m
    RobotGeometry robot = new RobotGeometry(0.80, 0.60, 0.08);
    DockingJigSpec jig = new DockingJigSpec("pit", new Pose2d(1.0, 2.0, Rotation2d.ZERO));

    // Pose 0° com bumpers: centro em (1.0 + 0.48, 2.0 + 0.38)
    Pose2d pose0 = DockOriginCalculator.computeRobotPose2d(
        jig, robot, new DockPoseSpec("0 deg", Rotation2d.fromDegrees(0), true));
    assertEquals(1.48, pose0.getX(), EPS);
    assertEquals(2.38, pose0.getY(), EPS);
    assertEquals(0.0, pose0.getRotation().getDegrees(), EPS);

    // Pose 90° com bumpers: comprimento e largura invertem no esquadro -> (1.0 + 0.38, 2.0 + 0.48)
    Pose2d pose90 = DockOriginCalculator.computeRobotPose2d(
        jig, robot, new DockPoseSpec("90 deg", Rotation2d.fromDegrees(90), true));
    assertEquals(1.38, pose90.getX(), EPS);
    assertEquals(2.48, pose90.getY(), EPS);
    assertEquals(90.0, pose90.getRotation().getDegrees(), EPS);

    // Pose 180° SEM bumpers: (1.0 + 0.40, 2.0 + 0.30)
    Pose2d pose180NoBumpers = DockOriginCalculator.computeRobotPose2d(
        jig, robot, new DockPoseSpec("180 deg no bumpers", Rotation2d.fromDegrees(180), false));
    assertEquals(1.40, pose180NoBumpers.getX(), EPS);
    assertEquals(2.30, pose180NoBumpers.getY(), EPS);
    assertEquals(180.0, Math.abs(pose180NoBumpers.getRotation().getDegrees()), EPS);
  }

  @Test
  void limelightAxisConverterRoundTripsAndAppliesCorrectSigns() {
    // Câmera: 0.30m frente, 0.15m esquerda (+Y NWU), 0.42m altura
    // Roll +2°, Pitch -20° NWU (lente apontada 20° para CIMA), Yaw +25° (CCW)
    Transform3d nwu = new Transform3d(
        new Translation3d(0.30, 0.15, 0.42),
        new Rotation3d(
            Units.degreesToRadians(2.0),
            Units.degreesToRadians(-20.0),
            Units.degreesToRadians(25.0)));

    double[] ll = LimelightAxisConverter.toLimelightRobotSpaceArray(nwu);
    assertArrayEquals(new double[] {0.30, -0.15, 0.42, 2.0, 20.0, 25.0}, ll, 1e-4);

    Transform3d back = LimelightAxisConverter.fromLimelightRobotSpaceArray(ll);
    assertEquals(nwu.getX(), back.getX(), EPS);
    assertEquals(nwu.getY(), back.getY(), EPS);
    assertEquals(nwu.getZ(), back.getZ(), EPS);
    assertEquals(
        0.0,
        QuaternionAverager.angularDistanceRadians(nwu.getRotation(), back.getRotation()),
        1e-6);
  }

  @Test
  void quaternionAveragerDoesNotBreakAt180DegreeWraparound() {
    // Média de +179° e -179° DEVE dar 180°, e NÃO 0° (falha clássica da média de Euler)
    List<Rotation3d> samples = List.of(
        new Rotation3d(0.0, 0.0, Units.degreesToRadians(179.0)),
        new Rotation3d(0.0, 0.0, Units.degreesToRadians(-179.0)),
        new Rotation3d(0.0, 0.0, Units.degreesToRadians(179.5)),
        new Rotation3d(0.0, 0.0, Units.degreesToRadians(-179.5)));

    var stats = QuaternionAverager.average(samples);
    Rotation3d expected = new Rotation3d(0.0, 0.0, Math.PI);

    double errDeg = Units.radiansToDegrees(
        QuaternionAverager.angularDistanceRadians(stats.mean(), expected));
    assertTrue(errDeg < 1e-5, "Erro angular esperado próximo de 0°, obtido: " + errDeg);
    assertTrue(Units.radiansToDegrees(stats.rmsAngularErrorRadians()) < 1.0);
  }

  @Test
  void syntheticMultiPoseRecoversExact6DofCameraTransform() {
    // Ground-truth desconhecido da câmera no robô
    Transform3d trueRobotToCam = new Transform3d(
        new Translation3d(0.285, -0.190, 0.415),
        new Rotation3d(
            Units.degreesToRadians(1.2),
            Units.degreesToRadians(-18.5),
            Units.degreesToRadians(-32.0)));

    RobotGeometry robot = new RobotGeometry(0.75, 0.70, 0.08);
    DockingJigSpec jig = new DockingJigSpec("oficina", new Pose2d(0.5, 0.5, Rotation2d.fromDegrees(15)));

    // Estaciona em 0° e em 90° e simula a leitura perfeita ^W T_C = ^W T_R * ^R T_C
    Pose3d robotPose1 = DockOriginCalculator.computeRobotPose3d(
        jig, robot, new DockPoseSpec("P1", Rotation2d.fromDegrees(0), true));
    Pose3d robotPose2 = DockOriginCalculator.computeRobotPose3d(
        jig, robot, new DockPoseSpec("P2", Rotation2d.fromDegrees(90), true));

    Pose3d camWorld1 = robotPose1.transformBy(trueRobotToCam);
    Pose3d camWorld2 = robotPose2.transformBy(trueRobotToCam);

    Transform3d est1 = LimelightAxisConverter.solveRobotToCamera(robotPose1, camWorld1);
    Transform3d est2 = LimelightAxisConverter.solveRobotToCamera(robotPose2, camWorld2);

    assertEquals(trueRobotToCam.getTranslation().getDistance(est1.getTranslation()), 0.0, EPS);
    assertEquals(trueRobotToCam.getTranslation().getDistance(est2.getTranslation()), 0.0, EPS);
    assertEquals(
        0.0,
        QuaternionAverager.angularDistanceRadians(trueRobotToCam.getRotation(), est1.getRotation()),
        EPS);
    assertEquals(
        0.0,
        QuaternionAverager.angularDistanceRadians(trueRobotToCam.getRotation(), est2.getRotation()),
        EPS);
  }
}