const el = (id) => document.getElementById(id);

let meta = null;
let lastState = null;

function showToast(msg, isError = false) {
  const t = el("toast");
  t.textContent = msg;
  t.className = "toast " + (isError ? "error" : "ok");
  setTimeout(() => t.classList.add("hidden"), 4500);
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

async function init() {
  meta = await api("GET", "/api/meta");
  el("robotTitle").textContent = `${meta.robotName} (Team ${meta.teamNumber}) — Calib Pipe ${meta.calibrationPipeline} / Comp Pipe ${meta.competitionPipeline}`;
  el("exportPathInput").value = meta.defaultOutputPath;

  const modePill = el("modePill");
  modePill.textContent = meta.simulationMode ? "MODO SIMULAÇÃO" : "MODO REAL (NT4)";
  modePill.className = "pill " + (meta.simulationMode ? "pill-warning" : "pill-neutral");

  const arenaSelect = el("arenaSelect");
  arenaSelect.innerHTML = meta.availableArenas
    .map((a) => `<option value="${a}">${a}</option>`)
    .join("");

  el("cameraCheckboxes").innerHTML = meta.availableCameras
    .map((c) => `<label class="toggle"><input type="checkbox" name="camSlot" value="${c}" checked /><span>${c}</span></label>`)
    .join("");

  bindEvents();
  await pollState();
  setInterval(pollState, 180);
}

function bindEvents() {
  document.querySelectorAll(".btn-chip").forEach((btn) => {
    btn.addEventListener("click", () => {
      const deg = btn.dataset.deg;
      el("headingInput").value = deg;
      const nextIdx = (lastState ? Math.max(0, ...Object.values(lastState.capturedPoseCounts || {})) : 0) + 1;
      el("dockLabelInput").value = `Pose ${nextIdx} — ${deg}°`;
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

  el("btnConfigure").addEventListener("click", async () => {
    try {
      const state = await api("POST", "/api/session/configure", {
        arenaName: el("arenaSelect").value,
        sourceMode: el("sourceModeSelect").value,
        cameras: selectedCameras(),
      });
      renderState(state);
      showToast("Sessão configurada e zerada.");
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
      showToast("Validação Cruzada (8C) em andamento com offsets aplicados...");
    } catch (e) { showToast(e.message, true); }
  });

  el("btnExport").addEventListener("click", async () => {
    try {
      const res = await api("POST", "/api/export", { outputPath: el("exportPathInput").value });
      renderState(res.state);
      el("codePreview").textContent = res.source;
      el("codePreview").classList.remove("hidden");
      el("btnCopyCode").classList.remove("hidden");
      showToast(`StasisConstants.java gravado em ${res.savedPath} e pipelines restauradas!`);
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

function renderState(s) {
  lastState = s;

  const ntPill = el("ntPill");
  ntPill.textContent = s.ntConnected ? "NT4 Conectado" : "NT4 Desconectado";
  ntPill.className = "pill " + (s.ntConnected ? "pill-success" : "pill-danger");

  el("phasePill").textContent = s.phase;

  const countsEntries = Object.entries(s.capturedPoseCounts || {});
  el("poseCountsSummary").textContent = countsEntries.length
    ? "Poses gravadas: " + countsEntries.map(([k, v]) => `${k}: ${v}`).join(" | ")
    : "Nenhuma pose gravada";

  // Monitores ao vivo
  const anyLocked = (s.liveMonitors || []).some((m) => m.state === "LOCKED");
  el("btnCommitCapture").disabled = !(s.phase === "CAPTURING_POSE" && anyLocked);

  el("monitorsGrid").innerHTML = (s.liveMonitors || []).map((m) => {
    const pct = Math.round((m.stabilityProgress || 0) * 100);
    const stdPos = m.posStdMm >= 0 ? `${m.posStdMm.toFixed(2)} mm` : "—";
    const stdRot = m.rotStdDeg >= 0 ? `${m.rotStdDeg.toFixed(2)}°` : "—";
    const stateClass = m.state === "LOCKED" ? "pill-success" : (m.state === "STABILIZING" ? "pill-accent" : "pill-neutral");
    return `
      <div class="monitor-card ${m.state === "LOCKED" ? "locked" : ""}">
        <div class="monitor-top">
          <strong>${m.ntName}</strong>
          <span class="pill ${stateClass}">${m.state}</span>
        </div>
        <div class="monitor-metrics">
          <div>Tags: <strong>${m.lastTagCount}</strong></div>
          <div>Inliers: <strong>${m.inlierCount}/${m.rawWindowCount}</strong></div>
          <div>σ Pos: <strong>${stdPos}</strong></div>
          <div>σ Rot: <strong>${stdRot}</strong></div>
        </div>
        <div class="progress-bar"><div class="progress-fill" style="width:${pct}%"></div></div>
      </div>`;
  }).join("");

  // Tabela de resultados (2C + 8B)
  const tbody = el("resultsTableBody");
  if (!s.solvedResults || s.solvedResults.length === 0) {
    tbody.innerHTML = `<tr><td colspan="7" class="empty-row">Capture ao menos 2 poses e clique em "Calcular Solução Global".</td></tr>`;
  } else {
    tbody.innerHTML = s.solvedResults.map((r) => `
      <tr>
        <td><strong>${r.ntName}</strong></td>
        <td>${r.posesUsed}</td>
        <td>[${r.xMeters.toFixed(4)}, ${r.yMeters.toFixed(4)}, ${r.zMeters.toFixed(4)}]</td>
        <td>[${r.rollDeg.toFixed(2)}, ${r.pitchDeg.toFixed(2)}, ${r.yawDeg.toFixed(2)}]</td>
        <td>${r.residualPosMm.toFixed(2)} mm / ${r.residualRotDeg.toFixed(2)}°</td>
        <td>${r.cadPosDeltaMm.toFixed(2)} mm / ${r.cadRotDeltaDeg.toFixed(2)}°</td>
        <td>
          <span class="pill ${r.approved ? "pill-success" : "pill-danger"}">
            ${r.approved ? "APROVADA" : "BLOQUEADA"}
          </span>
          ${r.blockingErrors.length ? `<ul class="err-list">${r.blockingErrors.map((e) => `<li>${e}</li>`).join("")}</ul>` : ""}
        </td>
      </tr>`).join("");
  }

  // Relatório 8C
  const cvBox = el("crossValBox");
  if (s.crossValidation) {
    const cv = s.crossValidation;
    cvBox.className = "crossval-box " + (cv.passed ? "ok" : "fail");
    cvBox.innerHTML = `
      <strong>Validação Cruzada (8C): ${cv.passed ? "APROVADA" : "REPROVADA"}</strong> —
      Erro máx. vs Gabarito: <strong>${cv.maxGroundTruthPosMm.toFixed(2)} mm / ${cv.maxGroundTruthRotDeg.toFixed(2)}°</strong> |
      Divergência máx. entre câmeras: <strong>${cv.maxInterCameraPosMm.toFixed(2)} mm / ${cv.maxInterCameraRotDeg.toFixed(2)}°</strong>
      ${cv.blockingErrors.length ? `<ul class="err-list">${cv.blockingErrors.map((e) => `<li>${e}</li>`).join("")}</ul>` : ""}
    `;
  } else {
    cvBox.classList.add("hidden");
  }

  // Exportação 5C
  el("btnExport").disabled = !s.exportUnlocked;
  const badge = el("exportLockBadge");
  badge.textContent = s.exportUnlocked ? "Desbloqueado — Pronto para Exportar" : "Bloqueado até 8B e 8C passarem";
  badge.className = "pill " + (s.exportUnlocked ? "pill-success" : "pill-danger");
}

init().catch((e) => showToast("Falha ao inicializar UI: " + e.message, true));