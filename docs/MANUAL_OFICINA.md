# STASIS — Manual Prático de Oficina e Pit

Este guia cobre o procedimento completo de bancada, oficina e campeonato para calibrar câmeras Limelight 3/4 com precisão milimétrica usando o **STASIS**.

---

## 1. Preparação Física da Arena

O STASIS depende de duas referências físicas rígidas: um **esquadro em L** (*Docking Jig*) no chão e **AprilTags** (`36h11`, $165{,}1\text{ mm}$) fixadas em paredes ou em um painel portátil.

### 1.1 Montagem do Esquadro em L
1. Fixe dois perfis retos (alumínio $1\times 1$ ou madeira rígida) formando exatamente **$90^\circ$** no chão.
2. O vértice interno do esquadro define a origem do gabarito $(X_{\text{jig}}, Y_{\text{jig}})$ no referencial **NWU**:
   * **$+X$ (Frente):** ao longo do lado longitudinal do esquadro (para onde o robô aponta em $0^\circ$).
   * **$+Y$ (Esquerda):** perpendicular a $+X$, apontando para a esquerda de quem olha para $+X$.
   * **$+Z$ (Cima):** perpendicular ao chão, apontando para o teto.
3. Garanta que o esquadro esteja firme (fita gaffer reforçada ou parafusado na base do painel portátil) para não deslocar quando o robô encostar.

### 1.2 Medição das AprilTags
Use uma trena a laser (ou trena metálica bem esticada) para medir o **centro geométrico** de cada AprilTag em relação à origem da arena:
* `xMeters`, `yMeters`: distância horizontal do centro da tag até a origem da arena.
* `zMeters`: altura do centro da tag em relação ao chão.
* `rollDeg`, `pitchDeg`, `yawDeg`: orientação da **face normal** da tag (o vetor que *sai* da frente da folha):
  * Tag em uma parede à frente do esquadro ($+X$), olhando de volta para o robô $\rightarrow$ `yawDeg: 180.0`.
  * Tag na parede à esquerda ($+Y$), olhando para o centro $\rightarrow$ `yawDeg: -90.0`.
  * Tag na parede à direita ($-Y$), olhando para o centro $\rightarrow$ `yawDeg: 90.0`.
  * Tag colada perfeitamente na vertical $\rightarrow$ `rollDeg: 0.0`, `pitchDeg: 0.0`.

> **Dica de precisão:** posicione pelo menos **3 a 4 tags** visíveis simultaneamente por câmera, variando altura ($Z$) e profundidade ($X$) entre $1{,}2\text{ m}$ e $2{,}5\text{ m}$ do esquadro. Evite colocar todas as tags na mesma linha reta.

---

## 2. Configuração dos Arquivos JSON

### 2.1 Perfil do Robô (`config/robot-profile.json`)
Preencha as dimensões reais do chassi e os valores nominais do CAD (**CAD Prior**):
* `frameLengthMeters`: comprimento total do chassi em $X$ (sem bumpers).
* `frameWidthMeters`: largura total do chassi em $Y$ (sem bumpers).
* `bumperThicknessMeters`: espessura de um lado do bumper (ex.: `0.085` para $8{,}5\text{ cm}$).
* `calibrationPipelineIndex`: índice de uma pipeline AprilTag dedicada na Limelight (ex.: `9`).
* `competitionPipelineIndex`: pipeline usada em partida (ex.: `0`), restaurada automaticamente após a exportação.
* `cadPrior`: pose nominal de cada câmera em **WPILib NWU** (`+X` frente, `+Y` esquerda, `+Z` cima; Pitch negativo = câmera olhando para cima; Yaw positivo = virada para a esquerda).

### 2.2 Perfil da Arena (`config/arenas/*.json`)
Edite `painel-pit.json` ou `oficina-360.json` com as coordenadas medidas na Seção 1.2.

---

## 3. Verificação Rápida de Sinais (Primeira Vez na Bancada)

Antes da primeira calibração oficial da temporada, faça este teste de 1 minuto para confirmar que os sinais da Limelight estão coerentes com o NWU:

1. Inicie o STASIS conectado ao robô (`./gradlew :stasis-server:run --no-configuration-cache`).
2. Na Etapa 1, clique em **Sincronizar Limelights** para enviar o `.fmap` para a pipeline de calibração.
3. Abra o **AdvantageScope** conectado ao NT4 do robô e arraste `/Stasis/ArenaTags/...`, `/Stasis/ExpectedRobotPose` e `/Stasis/Cameras/.../ObservedWorldPose` para a aba **3D Field**.
4. Confira visualmente:
   * A câmera aparece na altura ($Z$) e lado ($Y$) corretos em relação às tags?
   * Ao inclinar a câmera fisicamente para cima, o vetor frontal dela aponta para cima no 3D?
   * Ao girar o robô $90^\circ$ no sentido **anti-horário** (CCW), o Yaw aumenta em $+90^\circ$?

---

## 4. Fluxo Operacional de Calibração (Pit / Oficina)

### Etapa 1 — Setup & Arena
1. Abra `http://localhost:5808` (se houver reflexo forte no Pit, clique no ícone de **Sol/Lua** no topo direito para ativar o **Modo Claro de Pit**).
2. Confirme o badge **`NT4 Online`** em verde.
3. Selecione a arena (`painel-pit` ou `oficina-360`), o modo `MegaTag1 + .fmap` e marque as câmeras instaladas.
4. Clique em **Sincronizar Limelights** e depois em **Aplicar / Reiniciar Sessão**.

### Etapa 2 — Coleta Multi-Pose (Modo Stasis 3C)
1. Encoste o robô firmemente no esquadro em **$0^\circ$** (confira no diagrama 2D da tela se a seta da frente do robô e o switch **Com bumpers** batem com a posição física real).
2. Clique em **Iniciar Captura** e **não toque no robô**.
3. Aguarde os anéis de convergência chegarem a **100%** e ficarem verdes (`LOCKED`).
4. Clique em **Confirmar Travadas**.
5. Gire o robô no esquadro para uma nova orientação (ex.: **$90^\circ$** ou **$180^\circ$**), selecione o chip correspondente na tela e repita os passos 2 a 4.
   * *Mínimo recomendado:* **2 poses** por câmera (ideal: 3 ou 4 poses em $0^\circ, 90^\circ, 180^\circ, 270^\circ$).

### Etapa 3 — Solver Global (2C) e Travas de Segurança (8B + 8C)
1. Clique em **Calcular Solução (2C + 8B)**.
2. Verifique na tabela:
   * **Resíduo 2C:** diferença máxima entre as poses coletadas. Se passar do limite, o robô provavelmente não encostou direito no esquadro em uma das poses.
   * **Delta CAD (8B):** diferença entre a pose calculada e o CAD nominal. Se bloquear, confira se o `cadPrior` no `robot-profile.json` está correto ou se o suporte da câmera entortou.
3. Mantendo o robô encostado na pose atual do esquadro, clique em **Validação Cruzada (8C)**.
   * O STASIS aplicará os offsets calculados nas Limelights e verificará ao vivo se todas as câmeras estimam o robô na posição exata do esquadro e concordam entre si.

### Etapa 4 — Exportação (5C)
1. Assim que **8B** e **8C** estiverem verdes, o botão **Gerar StasisConstants.java** será desbloqueado.
2. Confira o caminho de destino e clique em **Gerar StasisConstants.java**.
3. O arquivo Java será salvo automaticamente e todas as Limelights voltarão para a `competitionPipelineIndex` (ex.: pipeline `0`) já com os offsets finais aplicados.

---

## 5. Modo de Emergência (`RAW_TAGS_EMERGENCY`)

Se no campeonato o upload de `.fmap` falhar (bloqueio de rede, firmware diferente ou falta de tempo), basta trocar **Fonte de Visão** na Etapa 1 para **`Raw Tags Locais (Emergência)`** e clicar em **Aplicar / Reiniciar Sessão**.

* O STASIS passará a ler `json` (`Results.Fiducial[].t6t_cs`) ou `targetpose_cameraspace` diretamente via NT4 e calculará $^W T_C$ localmente em Java.
* Todo o restante do fluxo (Modo Stasis 3C, Solver 2C, Travas 8B/8C e Exportação 5C) continua funcionando exatamente igual.

---

## 6. Troubleshooting Rápido de Pit

| Sintoma | Causa Provável | Solução |
|---|---|---|
| Badge **`NT4 Off`** em vermelho | Notebook fora da rede do robô ou `teamNumber` errado | Conecte ao rádio do robô ou passe `--args="--nt-server=10.XX.YY.2"` |
| Monitor preso em `WAITING` (0 tags) | Limelight fora da pipeline de calibração ou `.fmap` não carregado | Clique em **Sincronizar Limelights** ou troque para `RAW_TAGS_EMERGENCY` |
| Anel oscila e não trava (`STABILIZING`) | Vibração no robô, reflexo nas tags ou tag muito longe | Garanta o robô desligado/estático, reduza brilho direto sobre as tags ou aproxime o painel |
| Bloqueado por **Resíduo 2C** alto | Bumper deformado ou robô não encostou totalmente no esquadro | Refaça a sessão conferindo o switch **Com bumpers** e o encosto firme nos dois lados do L |
| Bloqueado por **Delta CAD (8B)** | Sinal invertido no `cadPrior` (ex.: $+Y$ vs $-Y$) ou suporte torto | Revise `robot-profile.json` no referencial NWU (`+Y` é esquerda, Pitch negativo olha para cima) |