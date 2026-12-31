<div align="center">
  <img src="stasis-server/src/main/resources/public/assets/stasis-logo-full.svg" alt="STASIS Logo" width="220" />

  <h1>STASIS</h1>
  <p><strong>Sistema Automatizado de Calibração Extrínseca 6-DoF para Robôs FRC</strong></p>

  <p>
    <img src="https://img.shields.io/badge/Java-25-2A9DF4?style=flat-square" alt="Java 25" />
    <img src="https://img.shields.io/badge/WPILib-2027-00E0FF?style=flat-square" alt="WPILib 2027" />
    <img src="https://img.shields.io/badge/Limelight-3%20%2F%204-FFCC00?style=flat-square" alt="Limelight 3/4" />
    <img src="https://img.shields.io/badge/Coordinate%20System-NWU-1B2A41?style=flat-square" alt="NWU" />
  </p>
</div>

---

## O que é o STASIS?

Do grego *stásis* ($\sigma\tau\acute{\alpha}\sigma\iota\varsigma$: equilíbrio, repouso), o **STASIS** elimina medições manuais com trena e transferidor na calibração de câmeras AprilTag em robôs da **FIRST Robotics Competition (FRC)**.

Encostando o robô em um esquadro físico rígido (*Docking Jig*) em duas ou mais orientações conhecidas, o STASIS coleta observações estabilizadas das Limelights, rejeita *outliers* de PnP, resolve a transformação extrínseca exata $^R T_C$ em 6 graus de liberdade (X, Y, Z, Roll, Pitch, Yaw) no referencial **WPILib NWU**, valida o resultado contra o CAD e entre múltiplas câmeras, e gera automaticamente o arquivo `StasisConstants.java` pronto para o código do robô.

---

## Principais Recursos

* **Multi-Pose Solver (2C):** combina capturas em múltiplas orientações no esquadro ($0^\circ$, $90^\circ$, $180^\circ$, $270^\circ$) usando média ponderada de quatérnions (método de Markley em $SO(3)$ via EJML), eliminando erros sistemáticos de encosto.
* **Modo Stasis (3C):** monitor de convergência em tempo real com rejeição de *outliers* por MAD (*Median Absolute Deviation*) que só libera a captura quando o desvio padrão de posição e rotação atinge estabilidade milimétrica.
* **Dual-Mode de Visão:**
  * `MEGATAG1_FMAP` (Primário): gera e envia o `.fmap` da sua oficina/Pit diretamente para a Limelight via HTTP REST.
  * `RAW_TAGS_EMERGENCY`: reconstrói $^W T_C$ localmente em Java a partir de detecções cruas (`t6t_cs` / `targetpose_cameraspace`), sem depender de `.fmap`.
* **Travas de Segurança Obrigatórias (8B & 8C):** bloqueia a exportação caso qualquer câmera divirja do **CAD Prior (8B)** ou falhe na **Validação Cruzada ao vivo (8C)** contra o gabarito e entre câmeras.
* **Web UI Embutida (Porta `5808`):** interface 100% offline com diagrama 2D NWU do esquadro, anéis radiais de convergência, Modo Escuro e **Modo Claro de Pit** (anti-reflexo).
* **Telemetria AdvantageScope:** publica tags da arena, pose esperada do robô e poses observadas das câmeras em `/Stasis/` via NetworkTables 4.

---

## Arquitetura do Projeto

```text
stasis/
├── config/
│   ├── robot-profile.json       # Geometria do chassi, bumpers, câmeras e CAD Priors
│   └── arenas/
│       ├── painel-pit.json      # Perfil portátil de competição (Pit)
│       └── oficina-360.json     # Perfil completo da oficina
├── stasis-core/                 # Biblioteca pura de matemática, filtros, solver e exportadores
│   └── src/main/java/frc/stasis/core/
│       ├── geometry/            # DockOriginCalculator, QuaternionAverager, LimelightAxisConverter, RawTagPoseEstimator
│       ├── filter/              # OutlierRejector (MAD), StasisConvergenceMonitor
│       ├── solver/              # MultiPoseSolver (2C), CalibrationValidator (8B/8C)
│       ├── export/              # FmapGenerator, JavaConstantsGenerator (5C)
│       └── io/                  # ConfigLoader
└── stasis-server/               # Servidor Javalin + Cliente NT4/HTTP + Web UI
    └── src/main/
        ├── java/frc/stasis/server/
        └── resources/public/    # Web UI (HTML/CSS/JS + SVGs)
```

---

## Requisitos

* **Java 25** (incluído no instalador do WPILib 2027)
* **WPILib 2027** (`alpha-8` ou superior) instalado localmente
* **Limelight 3 / 4** com firmware atualizado (para execução real)

---

## Início Rápido

### 1. Rodar a suíte de testes automatizados
```bash
./gradlew test --no-configuration-cache
```

### 2. Testar a Web UI em Modo Simulação (sem robô ligado)
```bash
./gradlew :stasis-server:run --args="--sim" --no-configuration-cache
```
Abra **`http://localhost:5808`** no navegador. O simulador emula duas Limelights com ruído gaussiano realista e desvio mecânico em relação ao CAD.

### 3. Executar no Pit / Oficina (com roboRIO e Limelights)
```bash
./gradlew :stasis-server:run --no-configuration-cache
```

**Opções de linha de comando suportadas:**
* `--sim` — ativa o backend simulado.
* `--port=5808` — altera a porta HTTP da Web UI.
* `--config=/caminho/para/config` — define o diretório dos arquivos JSON.
* `--nt-server=10.XX.YY.2` — sobrescreve o IP do servidor NetworkTables 4.

---

## Integração no Código do Robô

Após passar pelas travas **8B** e **8C**, o STASIS grava `StasisConstants.java` diretamente no caminho configurado em `robot-profile.json`. Para aplicar os offsets calibrados no boot do robô (ex.: no `RobotContainer.java` ou subsistema de visão):

```java
import frc.robot.generated.StasisConstants;

// Exemplo usando LimelightHelpers ou publicação direta via NT4:
StasisConstants.LIMELIGHT_POSE_SETS.forEach((ntName, poseSet) -> {
  // poseSet = [forward, right, up, rollDeg, pitchDeg, yawDeg]
  LimelightHelpers.setCameraPose_RobotSpace(
      ntName,
      poseSet[0], poseSet[1], poseSet[2],
      poseSet[3], poseSet[4], poseSet[5]);
});
```

Para fusão de poses no código WPILib (ex.: PhotonVision ou cálculos customizados em NWU), utilize diretamente `StasisConstants.ROBOT_TO_CAMERAS` (`Map<String, Transform3d>`).

---

## Documentação Adicional

* **[Manual Prático de Oficina e Pit](docs/MANUAL_OFICINA.md)** — passo a passo completo de montagem do esquadro, medição das tags, validação física de sinais e solução de problemas.