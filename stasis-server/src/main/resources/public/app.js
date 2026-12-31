const el = (id) => document.getElementById(id);

const RING_RADIUS = 23;
const RING_CIRCUMFERENCE = 2 * Math.PI * RING_RADIUS;

let meta = null;
let lastState = null;
let toastTimer = null;
let renderedMonitorKeys = "";

function showToast(msg, isError = false) {
  const t = el("toast");
  t.textContent = msg;
  t.className = "toast " + (isError ? "error" : "ok");
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => t.classList.add("hidden"), 4500);
}

async function api(method, url, body = null) {
  const opts = { method, headers: {} };
  if (body !== null) {
    opts.headers["Content-Type"] = "application/json";
    opts.body = JSON.stringify(body);
  }
  const res = await fetch(url, opts);
  const data = await res.json().catch(() => ({}));
  if (!res.ok) {
    throw new Error(data.error || `Erro HTTP ${res.status}`);
  }
  return data;
}

function selectedCameras() {
  return [...document.querySelectorAll('input[name="camSlot"]:checked')].map((c) => c.value);
}

function initTheme() {
  const saved = localStorage.getItem("stasis-theme") || "dark";
  document.documentElement.setAttribute("data-theme", saved);
  el("btnThemeToggle").addEventListener("click", () => {
    const current = document.documentElement.getAttribute("data-theme");
    const next = current === "dark" ? "light" : "dark";
    document.documentElement.setAttribute("data-theme", next);
    localStorage.setItem("stasis-theme", next);
  });
}

function updateDockVisualizer() {
  const deg = Number(el("headingInput").value) || 0;
  const withBumpers = el("withBumpersCheck").checked;
  const activeSet = new Set(selectedCameras());

  // NWU: +headingDeg é anti-horário (CCW), então no SVG (que gira horário) usamos -deg
  el("vizRobotGroup").setAttribute("transform", `translate(108 100) rotate(${-deg})`);
  el("vizHeadingLabel").textContent = `${deg}°`;
  el("vizBumpers").style.display = withBumpers ? "block" : "none";

  // Destaca botão preset correspondente
  document.querySelectorAll(".btn-chip").forEach((btn) => {
    btn.classList.toggle("active", Number(btn.dataset.deg) === ((deg % 360) + 360) % 360);
  });

  // Atualiza estado visual de cada câmera no diagrama 2D
  const monitorMap = new Map((lastState?.liveMonitors || []).map((m) => [m.camera, m.state]));
  ["FL", "FR", "BL", "BR"].forEach((slot) => {
    const node = el(`vizCam${slot}`);
    if (!node) return;
    if (!activeSet.has(slot)) {
      node.setAttribute("class", "viz-cam inactive");
      return;
    }
    const st = monitorMap.get(slot);
    if (st === "LOCKED") {
      node.setAttribute("class", "viz-cam locked");
    } else if (st === "STABILIZING") {
      node.setAttribute("class", "viz-cam stabilizing");
    } else {
      node.setAttribute("class", "viz-cam active");
    }
  });
}

async function init() {
  initTheme();
  meta = await api("GET", "/api/meta");

  el("robotTitle").textContent =
    `${meta.robotName} · Team ${meta.teamNumber} · Pipe Calib ${meta.calibrationPipeline} / Comp ${meta.competitionPipeline}`;
  el("exportPathInput").value = meta.defaultOutputPath;

  const modePill = el("modePill");
  modePill.textContent = meta.simulationMode ? "SIMULAÇÃO" : "REAL (NT4)";
  modePill.className = "pill " + (meta.simulationMode ? "pill-gold" : "pill-neutral");

  el("arenaSelect").innerHTML = meta.availableArenas
    .map((a) => `<option value="${a}">${a}</option>`)
    .join("");

  el("cameraCheckboxes").innerHTML = meta.availableCameras
    .map((c) => `
      <label class="cam-chip">
        <input type="checkbox" name="camSlot" value="${c}" checked />
        <span class="cam-chip-dot"></span>
        <span>${c}</span>
      </label>`)
    .join("");

  bindEvents();
  updateDockVisualizer();
  await pollState();
  setInterval(pollState, 180);
}

function bindEvents() {
  el("headingInput").addEventListener("input", updateDockVisualizer);
  el("withBumpersCheck").addEventListener("change", updateDockVisualizer);
  el("cameraCheckboxes").addEventListener("change", updateDockVisualizer);

  document.querySelectorAll(".btn-chip").forEach((btn) => {
    btn.addEventListener("click", () => {
      const deg = btn.dataset.deg;
      el("headingInput").value = deg;
      const maxPoses = lastState ? Math.max(0, ...Object.values(lastState.capturedPoseCounts || {})) : 0;
      el("dockLabelInput").value = `Pose ${maxPoses + 1} — ${deg}°`;
      updateDockVisualizer();
    });
  });

  el("btnDownloadFmap").addEventListener("click", () => {
    const arena = el("arenaSelect").value;
    window.location.href = `/api/arenas/${encodeURIComponent(arena)}/fmap`;
  });

  el("btnSyncFmap").addEventListener("click", async () => {
    try {
      const data = await api("POST", "/api/session/sync-fmap");
      const summary = data.reports.map((r) => `${r.host}: ${r.success ? "OK" : r.message}`).join(" | ");
      showToast("Sync .fmap: " + summary, data.reports.some((r) => !r.success));
    } catch (e) { showToast(e.message, true); }
  });

  el("btnRestoreComp").addEventListener("click", async () => {
    try {
      await api("POST", "/api/restore-competition");
      showToast("Pipelines de competição restauradas nas Limelights.");
    } catch (e) { showToast(e.message, true); }
  });

  el("btnConfigure").addEventListener("click", async () => {
    try {
      const state = await api("POST", "/api/session/configure", {
        arenaName: el("arenaSelect").value,
        sourceMode: el("sourceModeSelect").value,
        cameras: selectedCameras(),
      });
      renderState(state);
      showToast("Sessão configurada e pronta para coleta.");
    } catch (e) { showToast(e.message, true); }
  });

  el("btnStartCapture").addEventListener("click", async () => {
    try {
      const state = await api("POST", "/api/capture/start", {
        label: el("dockLabelInput").value,
        headingDeg: Number(el("headingInput").value),
        withBumpers: el("withBumpersCheck").checked,
        cameras: selectedCameras(),
      });
      renderState(state);
      showToast("Coleta iniciada em Modo Stasis...");
    } catch (e) { showToast(e.message, true); }
  });

  el("btnCommitCapture").addEventListener("click", async () => {
    try {
      const res = await api("POST", "/api/capture/commit");
      renderState(res.state);
      showToast(`Capturas salvas: ${res.committed.join(", ")}`);
    } catch (e) { showToast(e.message, true); }
  });

  el("btnSolve").addEventListener("click", async () => {
    try {
      const state = await api("POST", "/api/solve");
      renderState(state);
      showToast("Solver Multi-Pose (2C) e validação CAD (8B) concluídos.");
    } catch (e) { showToast(e.message, true); }
  });

  el("btnCrossVal").addEventListener("click", async () => {
    try {
      const state = await api("POST", "/api/cross-validate/start", {
        label: `Validação 8C (${el("headingInput").value}°)`,
        headingDeg: Number(el("headingInput").value),
        withBumpers: el("withBumpersCheck").checked,
        cameras: selectedCameras(),
      });
      renderState(state);
      showToast("Validação Cruzada (8C) em andamento...");
    } catch (e) { showToast(e.message, true); }
  });

  el("btnExport").addEventListener("click", async () => {
    try {
      const res = await api("POST", "/api/export", { outputPath: el("exportPathInput").value });
      renderState(res.state);
      el("codePreview").textContent = res.source;
      el("codePreview").classList.remove("hidden");
      el("btnCopyCode").classList.remove("hidden");
      showToast(`StasisConstants.java gravado em ${res.savedPath}`);
    } catch (e) { showToast(e.message, true); }
  });

  el("btnCopyCode").addEventListener("click", async () => {
    await navigator.clipboard.writeText(el("codePreview").textContent);
    showToast("Código copiado para a área de transferência.");
  });
}

async function pollState() {
  try {
    const state = await api("GET", "/api/state");
    renderState(state);
  } catch (_) {}
}

function updateStepper(s) {
  const counts = Object.values(s.capturedPoseCounts || {});
  const hasMinPoses = counts.length > 0 && counts.some((v) => v >= 2);
  const hasSolved = (s.solvedResults || []).length > 0;
  const cvPassed = Boolean(s.crossValidation?.passed);

  let activeStep = 1;
  if (s.exportUnlocked || s.phase === "EXPORTED") activeStep = 4;
  else if (hasSolved || s.phase === "CROSS_VALIDATING") activeStep = 3;
  else if (s.phase === "CAPTURING_POSE" || counts.length > 0 || s.phase === "READY") activeStep = 2;

  document.querySelectorAll(".step-item").forEach((item) => {
    const n = Number(item.dataset.step);
    const done =
      (n === 1 && s.phase !== "IDLE") ||
      (n === 2 && hasMinPoses) ||
      (n === 3 && hasSolved && cvPassed) ||
      (n === 4 && s.phase === "EXPORTED");

    item.classList.toggle("done", done && n !== activeStep);
    item.classList.toggle("active", n === activeStep);
  });
}

function renderMonitors(monitors) {
  const grid = el("monitorsGrid");
  const keys = monitors.map((m) => m.camera).join(",");

  if (keys !== renderedMonitorKeys) {
    renderedMonitorKeys = keys;
    grid.innerHTML = monitors.map((m) => `
      <div class="monitor-card" data-cam="${m.camera}">
        <div class="ring-wrap">
          <svg class="ring-svg" viewBox="0 0 56 56" width="56" height="56">
            <circle class="ring-bg" cx="28" cy="28" r="${RING_RADIUS}" />
            <circle class="ring-fill" cx="28" cy="28" r="${RING_RADIUS}"
                    stroke-dasharray="${RING_CIRCUMFERENCE.toFixed(2)}"
                    stroke-dashoffset="${RING_CIRCUMFERENCE.toFixed(2)}" />
          </svg>
          <span class="ring-pct mono">0%</span>
        </div>
        <div class="monitor-body">
          <div class="monitor-top">
            <span class="monitor-name">${m.ntName}</span>
            <span class="pill pill-neutral m-state">WAITING</span>
          </div>
          <div class="monitor-metrics mono">
            <div>Tags: <strong class="m-tags">0</strong></div>
            <div>Inliers: <strong class="m-inliers">0/0</strong></div>
            <div>σ Pos: <strong class="m-pos">—</strong></div>
            <div>σ Rot: <strong class="m-rot">—</strong></div>
          </div>
        </div>
      </div>`).join("");
  }

  // Atualização incremental sem recriar DOM (mantém animação suave do anel)
  monitors.forEach((m) => {
    const card = grid.querySelector(`.monitor-card[data-cam="${m.camera}"]`);
    if (!card) return;

    const pct = Math.max(0, Math.min(100, Math.round((m.stabilityProgress || 0) * 100)));
    const offset = RING_CIRCUMFERENCE * (1 - pct / 100);
    const stdPos = m.posStdMm >= 0 ? `${m.posStdMm.toFixed(2)} mm` : "—";
    const stdRot = m.rotStdDeg >= 0 ? `${m.rotStdDeg.toFixed(2)}°` : "—";

    const cardState = m.state === "LOCKED" ? "locked" : (m.state === "STABILIZING" ? "stabilizing" : "");
    card.className = `monitor-card ${cardState}`;
    card.querySelector(".ring-fill").style.strokeDashoffset = offset.toFixed(2);
    card.querySelector(".ring-pct").textContent = `${pct}%`;

    const badge = card.querySelector(".m-state");
    badge.textContent = m.state;
    badge.className = "pill m-state " + (
      m.state === "LOCKED" ? "pill-success" :
      m.state === "STABILIZING" ? "pill-cyan" : "pill-neutral"
    );

    card.querySelector(".m-tags").textContent = m.lastTagCount;
    card.querySelector(".m-inliers").textContent = `${m.inlierCount}/${m.rawWindowCount}`;
    card.querySelector(".m-pos").textContent = stdPos;
    card.querySelector(".m-rot").textContent = stdRot;
  });
}

function renderState(s) {
  lastState = s;

  const ntPill = el("ntPill");
  ntPill.className = "pill " + (s.ntConnected ? "pill-success" : "pill-danger");
  el("ntPillText").textContent = s.ntConnected ? "NT4 Online" : "NT4 Off";

  const phasePill = el("phasePill");
  phasePill.textContent = s.phase;
  phasePill.className = "pill " + (
    s.phase === "EXPORTED" ? "pill-success" :
    s.phase === "CROSS_VALIDATING" ? "pill-gold" : "pill-cyan"
  );

  updateStepper(s);

  const countsEntries = Object.entries(s.capturedPoseCounts || {});
  el("poseCountsSummary").innerHTML = countsEntries.length
    ? countsEntries.map(([k, v]) => `<span class="pill ${v >= 2 ? "pill-success" : "pill-azure"} mono">${k}: ${v} poses</span>`).join("")
    : `<span class="pill pill-neutral">0 poses gravadas</span>`;

  const monitors = s.liveMonitors || [];
  const anyLocked = monitors.some((m) => m.state === "LOCKED");
  el("btnCommitCapture").disabled = !(s.phase === "CAPTURING_POSE" && anyLocked);
  renderMonitors(monitors);
  updateDockVisualizer();

  const tbody = el("resultsTableBody");
  if (!s.solvedResults || s.solvedResults.length === 0) {
    tbody.innerHTML = `<tr><td colspan="7" class="empty-row">Capture ao menos 2 poses na etapa anterior e clique em "Calcular Solução".</td></tr>`;
  } else {
    tbody.innerHTML = s.solvedResults.map((r) => `
      <tr>
        <td><strong>${r.ntName}</strong></td>
        <td class="mono">${r.posesUsed}</td>
        <td class="mono">[${r.xMeters.toFixed(4)}, ${r.yMeters.toFixed(4)}, ${r.zMeters.toFixed(4)}]</td>
        <td class="mono">[${r.rollDeg.toFixed(2)}, ${r.pitchDeg.toFixed(2)}, ${r.yawDeg.toFixed(2)}]</td>
        <td class="mono">${r.residualPosMm.toFixed(2)} mm · ${r.residualRotDeg.toFixed(2)}°</td>
        <td class="mono">${r.cadPosDeltaMm.toFixed(2)} mm · ${r.cadRotDeltaDeg.toFixed(2)}°</td>
        <td>
          <span class="pill ${r.approved ? "pill-success" : "pill-danger"}">
            ${r.approved ? "APROVADA" : "BLOQUEADA"}
          </span>
          ${r.blockingErrors.length ? `<ul class="err-list">${r.blockingErrors.map((e) => `<li>${e}</li>`).join("")}</ul>` : ""}
        </td>
      </tr>`).join("");
  }

  const cvBox = el("crossValBox");
  if (s.crossValidation) {
    const cv = s.crossValidation;
    cvBox.className = "crossval-box " + (cv.passed ? "ok" : "fail");
    cvBox.innerHTML = `
      <strong>Validação Cruzada (8C): ${cv.passed ? "APROVADA" : "REPROVADA"}</strong><br/>
      Erro máx. vs Gabarito: <span class="mono"><strong>${cv.maxGroundTruthPosMm.toFixed(2)} mm</strong> / <strong>${cv.maxGroundTruthRotDeg.toFixed(2)}°</strong></span>
      &nbsp;·&nbsp;
      Divergência entre câmeras: <span class="mono"><strong>${cv.maxInterCameraPosMm.toFixed(2)} mm</strong> / <strong>${cv.maxInterCameraRotDeg.toFixed(2)}°</strong></span>
      ${cv.blockingErrors.length ? `<ul class="err-list">${cv.blockingErrors.map((e) => `<li>${e}</li>`).join("")}</ul>` : ""}
    `;
  } else {
    cvBox.classList.add("hidden");
  }

  el("btnExport").disabled = !s.exportUnlocked;
  const badge = el("exportLockBadge");
  badge.textContent = s.exportUnlocked ? "Desbloqueado — Pronto para Exportar" : "Bloqueado até 8B e 8C passarem";
  badge.className = "pill " + (s.exportUnlocked ? "pill-success" : "pill-danger");
}

init().catch((e) => showToast("Falha ao inicializar UI: " + e.message, true));