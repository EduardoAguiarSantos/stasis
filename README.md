<div align="center">
  <img src="stasis-server/src/main/resources/public/assets/stasis-logo-full.svg" alt="STASIS Logo" width="220" />

  <h1>STASIS</h1>
  <p><strong>Sistema Automatizado de Calibração Extrínseca 6-DoF para Robôs FRC</strong></p>

  <p>
    <img src="https://img.shields.io/badge/Java-25-2A9DF4?style=flat-square" alt="Java 25" />
    <img src="https://img.shields.io/badge/WPILib-2027-00E0FF?style=flat-square" alt="WPILib 2027" />
    <img src="https://img.shields.io/badge/Protocol-NT4%20(2026%2B)-2EA043?style=flat-square" alt="NT4 2026+" />
    <img src="https://img.shields.io/badge/Limelight-3%20%2F%204-FFCC00?style=flat-square" alt="Limelight 3/4" />
    <img src="https://img.shields.io/badge/Coordinate%20System-NWU-1B2A41?style=flat-square" alt="NWU" />
  </p>
</div>

---

## O que é o STASIS?

Do grego *stásis* ($\sigma\tau\acute{\alpha}\sigma\iota\varsigma$: equilíbrio, repouso), o **STASIS** é um sistema de calibração extrínseca multi-pose de câmeras AprilTag para robôs da **FIRST Robotics Competition (FRC)**, combinando um núcleo matemático em Java (`stasis-core`) com uma aplicação standalone com interface Web voltada para operação rápida no Pit (`stasis-server`).

* **Portal / VendorDep:** https://eduardoaguiarsantos.github.io/stasis/
* **Downloads (Pit Bundle ZIP):** https://github.com/EduardoAguiarSantos/stasis/releases/latest
* **Manual de Oficina:** [docs/MANUAL_OFICINA.md](docs/MANUAL_OFICINA.md)

---

## Compatibilidade (WPILib 2027 vs. NT4 / Robôs 2026+)

> **Resumo importante:**
>
> * **Para compilar o código do STASIS, rodar o servidor no notebook ou instalar o VendorDep (`stasis-core`)** em um projeto de robô, é necessário **Java 25 + WPILib 2027**.
> * **Para calibrar um robô no Pit, o STASIS funciona com qualquer robô FRC (incluindo WPILib 2026 / Java 17) enquanto o protocolo de comunicação for NetworkTables 4 (NT4).**

Nenhuma parte do código do STASIS precisa rodar dentro do roboRIO durante a calibração: o `STASIS-Pit-Bundle` já embute o `stasis-core` e toda a matemática executa localmente no notebook do Pit lendo as observações das Limelights via **NT4 (porta `5810`)**.

### Usando o `StasisConstants.java` gerado em um robô WPILib 2026

Como o único artefato levado para o projeto do robô é o `StasisConstants.java` (que usa apenas `Transform3d`, `Translation3d` e `Rotation3d` nativos da WPILib), basta trocar as 3 linhas de `import` no topo do arquivo ao colá-lo em um projeto **2026**:

```java
// WPILib 2027 (padrão gerado pelo STASIS)
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;

// WPILib 2026 (ajuste apenas os 3 imports abaixo)
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
```

---

## Arquitetura do Projeto

| Módulo | Papel | Onde roda |
| :--- | :--- | :--- |
| **`stasis-core`** | Biblioteca matemática ($SE(3)$, Média de Quatérnions de Markley via EJML, gerador de `.fmap`, travas **8B/8C** e gerador de `StasisConstants.java`) | Embutida no `stasis-server` e publicada como VendorDep Maven (`frc.stasis:stasis-core`) |
| **`stasis-server`** | Servidor Javalin (`http://localhost:5808`), cliente NT4 (`Nt4VisionClient`) e Web UI em tempo real com SVG e anéis de convergência | Notebook do Pit (`STASIS-Pit-Bundle.zip`) |

---

## Uso no Pit (Recomendado — Sem Precisar de Gradle)

1. Certifique-se de ter **Java 25** instalado no notebook do Pit.
2. Baixe o **`STASIS-Pit-Bundle-<versao>.zip`** mais recente na aba [Releases](https://github.com/EduardoAguiarSantos/stasis/releases/latest) e extraia em qualquer pasta.
   * O pacote já inclui os **binários nativos JNI multiplataforma** da WPILib (`ntcore`, `wpinet`, `wpiutil` e `datalog`) para **Windows (`.dll`), Linux x64 (`.so`) e macOS (`.dylib`)**.
3. Configure os arquivos dentro da pasta `config/` do pacote extraído:
   * `config/robot.json` — número da equipe, dimensões do robô **com bumpers**, nomes das Limelights no NT4, índices de pipeline (calibração vs. competição) e poses nominais do CAD (referência da trava **8B**).
   * `config/arenas/<sua-arena>.json` — coordenadas medidas das AprilTags da oficina/Pit em relação à origem $(0, 0, 0)$ do esquadro.
4. Conecte o notebook na rede do robô e abra o STASIS:
   * **Windows:** clique duplo em `Abrir-STASIS-Pit.bat` (ou `Abrir-STASIS-Sim.bat` para modo simulação).
   * **Linux / macOS:** `./abrir-stasis.sh` (ou `./abrir-stasis.sh --sim`).
5. Acesse `http://localhost:5808` e siga as 4 etapas:
   1. **Arena e `.fmap`:** baixe/sincronize o `.fmap` na pipeline de calibração da Limelight (ex.: Pipeline `9`), mantendo intacta a pipeline de competição (ex.: Pipeline `0`).
   2. **Coleta Multi-Pose:** encoste os bumpers no esquadro nas poses indicadas até os anéis de convergência estabilizarem.
   3. **Solver e Travas:** execute o solver e valide as travas **8B (Delta CAD)** e **8C (Convergência)**.
   4. **Exportação:** salve o `StasisConstants.java` em `src/main/java/frc/robot/` e aplique os `Transform3d` nas Limelights no boot do `VisionSubsystem` (invertendo o sinal do eixo `Y`: `side = -robotToCam.getY()`, pois WPILib NWU usa $+Y$ à esquerda e a Limelight usa $+side$ à direita).

---

## Instalação do VendorDep no Projeto do Robô (Opcional — WPILib 2027)

O VendorDep **não é obrigatório** para calibrar nem para usar o `StasisConstants.java`. Instale-o apenas se o código do seu robô (Java 25 / WPILib 2027) importar classes `frc.stasis.*` diretamente:

1. No VS Code da WPILib, abra a paleta (`Ctrl + Shift + P`) → **WPILib: Manage Vendor Libraries** → **Install new libraries (online)**.
2. Cole a URL:

```text
https://eduardoaguiarsantos.github.io/stasis/Stasis.json
```

---

## Desenvolvimento, Build e Release

### Build local de todos os artefatos

Na raiz do repositório (requer JDK 25):

```bash
./gradlew clean packageRelease --no-configuration-cache
```

Os artefatos são gerados em `build/release/`:

* `STASIS-Pit-Bundle-<versao>.zip`
* `Stasis.json` (expandido automaticamente de `vendordeps/Stasis.json.template`)
* `maven/` (repositório Maven estático do `stasis-core`)

### Publicação automatizada (GitHub Actions)

A versão é centralizada em `gradle.properties` (para builds locais) e injetada automaticamente a partir da tag Git no workflow `.github/workflows/release.yml`:

```bash
git add .
git commit -m "chore(release): prepara versao 1.x.y"
git push origin main

git tag v1.x.y
git push origin v1.x.y
```

Ao enviar uma tag `v*`, o GitHub Actions executa os testes, gera o `packageRelease` com `-PstasisVersion="${GITHUB_REF_NAME#v}"`, publica o portal + `Stasis.json` + `maven/` no **GitHub Pages** e cria o **GitHub Release** com o `STASIS-Pit-Bundle.zip`.

---

## Licença

Distribuído sob a licença **MIT**.