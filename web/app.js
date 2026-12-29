import { EXAMPLES, SYNTAX_CARDS } from "./examples.js";
import { highlightPartdown } from "./highlighter.js";
import { CadViewport } from "./viewport.js";

const els = {
  versionBadge: document.getElementById("version-badge"),
  exampleSelect: document.getElementById("example-select"),
  exampleTitle: document.getElementById("example-title"),
  exampleSubtitle: document.getElementById("example-subtitle"),
  pdVersionPill: document.getElementById("pd-version-pill"),
  statusPill: document.getElementById("status-pill"),
  statusText: document.getElementById("status-text"),
  cacheBadge: document.getElementById("cache-badge"),
  btnPreviewStep: document.getElementById("btn-preview-step"),
  btnExportStep: document.getElementById("btn-export-step"),
  btnCompile: document.getElementById("btn-compile"),
  autoCompile: document.getElementById("auto-compile"),
  editorInput: document.getElementById("editor-input"),
  editorHighlight: document.getElementById("editor-highlight"),
  editorGutter: document.getElementById("editor-gutter"),
  quickParams: document.getElementById("quick-params"),
  quickParamsList: document.getElementById("quick-params-list"),
  paramsContainer: document.getElementById("params-container"),
  paramCountBadge: document.getElementById("param-count-badge"),
  btnResetParams: document.getElementById("btn-reset-params"),
  btnResetParamsInline: document.getElementById("btn-reset-params-inline"),
  guideContainer: document.getElementById("guide-container"),
  glCanvas: document.getElementById("gl-canvas"),
  gizmoCanvas: document.getElementById("gizmo-canvas"),
  hudDims: document.getElementById("hud-dims"),
  vpErrorBanner: document.getElementById("vp-error-banner"),
  clipSlider: document.getElementById("clip-slider"),
  clipReadout: document.getElementById("clip-readout"),
  btnClipFlip: document.getElementById("btn-clip-flip"),
  btnOrtho: document.getElementById("btn-ortho"),
  btnGrid: document.getElementById("btn-grid"),
  btnBbox: document.getElementById("btn-bbox"),
  btnFrames: document.getElementById("btn-frames"),
  btnColor: document.getElementById("btn-color"),
  metricsGrid: document.getElementById("metrics-grid"),
  diagnosticsList: document.getElementById("diagnostics-list"),
  diagBadge: document.getElementById("diag-badge"),
  checksBadge: document.getElementById("checks-badge"),
  checksPmiContent: document.getElementById("checks-pmi-content"),
  stepModal: document.getElementById("step-modal"),
  stepModalBackdrop: document.getElementById("step-modal-backdrop"),
  stepModalTitle: document.getElementById("step-modal-title"),
  stepModalMeta: document.getElementById("step-modal-meta"),
  stepPreviewCode: document.getElementById("step-preview-code"),
  btnCopyStep: document.getElementById("btn-copy-step"),
  btnDownloadStepModal: document.getElementById("btn-download-step-modal"),
  btnCloseStep: document.getElementById("btn-close-step"),
  splitter: document.getElementById("splitter"),
  paneLeft: document.getElementById("pane-left"),
  workspace: document.getElementById("workspace"),
};

const state = {
  workerReady: false,
  compiling: false,
  pendingCompile: null,
  nextRequestId: 1,
  activeExampleId: EXAMPLES[0].id,
  overrides: {},
  lastReport: null,
  lastStepText: null,
  lastStepName: "part",
  errorLines: new Set(),
  warnLines: new Set(),
  clipAxis: 0,
  clipFraction: 0.5,
  clipSign: 1,
  debounceTimer: null,
  autoFitNext: true,
};

const viewport = new CadViewport(els.glCanvas, els.gizmoCanvas);
const worker = new Worker("./worker.js", { type: "module" });

function escapeHtml(text) {
  return String(text)
    .replace(/&/g, "&amp;")
    .replace(/</g, "&lt;")
    .replace(/>/g, "&gt;")
    .replace(/"/g, "&quot;");
}

function fmtNum(v, digits = 2) {
  if (typeof v !== "number" || !Number.isFinite(v)) return "—";
  return Number(v.toFixed(digits)).toString();
}

function unitForParamKind(kind) {
  switch (kind) {
    case "Length": return "mm";
    case "Angle": return "deg";
    case "Mass": return "g";
    default: return "";
  }
}

function stepForParam(p) {
  if (p.kind === "Count") return 1;
  const span = p.bounded ? Math.abs(p.range[1] - p.range[0]) : Math.abs(p.default || 10);
  if (span <= 2) return 0.05;
  if (span <= 10) return 0.1;
  if (span <= 50) return 0.5;
  return 1;
}

function setStatus(kind, text) {
  els.statusPill.className = `status-pill status-${kind}`;
  els.statusText.textContent = text;
}

function updateEditorPresentation() {
  const src = els.editorInput.value;
  els.editorHighlight.innerHTML = highlightPartdown(src);
  const lineCount = src.split("\n").length;
  let gutterHtml = "";
  for (let i = 1; i <= lineCount; i++) {
    const cls = state.errorLines.has(i)
      ? "gutter-line line-err"
      : state.warnLines.has(i)
      ? "gutter-line line-warn"
      : "gutter-line";
    gutterHtml += `<div class="${cls}">${i}</div>`;
  }
  els.editorGutter.innerHTML = gutterHtml;
  syncEditorScroll();
}

function syncEditorScroll() {
  els.editorHighlight.scrollTop = els.editorInput.scrollTop;
  els.editorHighlight.scrollLeft = els.editorInput.scrollLeft;
  els.editorGutter.scrollTop = els.editorInput.scrollTop;
}

function jumpToLine(line, col = 1) {
  // Switch left tab to code
  activateLeftTab("code");
  const src = els.editorInput.value;
  const lines = src.split("\n");
  let offset = 0;
  for (let i = 0; i < Math.min(line - 1, lines.length); i++) {
    offset += lines[i].length + 1;
  }
  offset += Math.max(0, col - 1);
  els.editorInput.focus();
  els.editorInput.setSelectionRange(offset, offset);
  const lineHeight = 19.375;
  els.editorInput.scrollTop = Math.max(0, (line - 4) * lineHeight);
  syncEditorScroll();
}

function requestCompile({ autoFit = false } = {}) {
  if (autoFit) state.autoFitNext = true;
  const payload = {
    source: els.editorInput.value,
    overridesJson: JSON.stringify(state.overrides),
  };
  if (!state.workerReady || state.compiling) {
    state.pendingCompile = payload;
    return;
  }
  dispatchCompile(payload);
}

function dispatchCompile(payload) {
  state.compiling = true;
  const id = state.nextRequestId++;
  setStatus("loading", "Compiling B-rep…");
  worker.postMessage({
    type: "compile",
    id,
    source: payload.source,
    overridesJson: payload.overridesJson,
  });
}

function scheduleAutoCompile(delayMs = 240) {
  if (!els.autoCompile.checked) return;
  clearTimeout(state.debounceTimer);
  state.debounceTimer = setTimeout(() => requestCompile({ autoFit: false }), delayMs);
}

function sanitizeFilename(name) {
  return (name || "part")
    .toLowerCase()
    .replace(/[^a-z0-9]+/g, "-")
    .replace(/^-+|-+$/g, "") || "part";
}

function downloadStepText(stepText, partName) {
  const blob = new Blob([stepText], { type: "application/step;charset=utf-8" });
  const url = URL.createObjectURL(blob);
  const a = document.createElement("a");
  a.href = url;
  a.download = `${sanitizeFilename(partName)}.step`;
  document.body.appendChild(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}

function updateClipReadout() {
  if (state.clipAxis === 0) {
    els.clipSlider.classList.add("hidden");
    els.clipReadout.classList.add("hidden");
    els.btnClipFlip.classList.add("hidden");
    return;
  }
  els.clipSlider.classList.remove("hidden");
  els.clipReadout.classList.remove("hidden");
  els.btnClipFlip.classList.remove("hidden");
  const axisName = ["", "X", "Y", "Z"][state.clipAxis];
  const op = state.clipSign > 0 ? "≤" : "≥";
  const mm = viewport.getClipWorldOffset();
  els.clipReadout.textContent = `${axisName} ${op} ${fmtNum(mm, 1)} mm`;
}

function renderParameters(params) {
  const list = Array.isArray(params) ? params : [];
  els.paramCountBadge.textContent = String(list.length);

  if (list.length === 0) {
    els.quickParams.classList.add("hidden");
    els.paramsContainer.innerHTML = `<div class="empty-state">This part declares no <code>param</code> inputs. Add <code>param w: length = 40 in 20..80</code> to create live controls.</div>`;
    return;
  }

  els.quickParams.classList.remove("hidden");

  const bindControl = (container, compact) => {
    container.innerHTML = "";
    for (const p of list) {
      const unit = unitForParamKind(p.kind);
      const step = stepForParam(p);
      const min = p.bounded ? p.range[0] : Math.min(p.default * 0.25, p.default - 20);
      const max = p.bounded ? p.range[1] : Math.max(p.default * 2.5, p.default + 20);
      const val = state.overrides[p.name] ?? p.value;

      const row = document.createElement("div");
      row.className = compact ? "quick-param-row" : "param-card";

      const rangeInput = document.createElement("input");
      rangeInput.type = "range";
      rangeInput.min = String(min);
      rangeInput.max = String(max);
      rangeInput.step = String(step);
      rangeInput.value = String(val);

      const numInput = document.createElement("input");
      numInput.type = "number";
      if (p.bounded) {
        numInput.min = String(min);
        numInput.max = String(max);
      }
      numInput.step = String(step);
      numInput.value = fmtNum(val, p.kind === "Count" ? 0 : 2);

      const applyValue = (raw, immediate) => {
        let num = Number(raw);
        if (!Number.isFinite(num)) return;
        if (p.kind === "Count") num = Math.round(num);
        if (p.bounded) num = Math.max(min, Math.min(max, num));
        state.overrides[p.name] = num;
        // Keep mirrored controls across quick strip & full tab synchronized
        document.querySelectorAll(`[data-param-range="${p.name}"]`).forEach((el) => {
          el.value = String(num);
        });
        document.querySelectorAll(`[data-param-num="${p.name}"]`).forEach((el) => {
          if (el !== document.activeElement) {
            el.value = fmtNum(num, p.kind === "Count" ? 0 : 2);
          }
        });
        if (immediate) requestCompile({ autoFit: false });
        else scheduleAutoCompile(50);
      };

      rangeInput.dataset.paramRange = p.name;
      numInput.dataset.paramNum = p.name;
      rangeInput.addEventListener("input", () => applyValue(rangeInput.value, false));
      rangeInput.addEventListener("change", () => applyValue(rangeInput.value, true));
      numInput.addEventListener("change", () => applyValue(numInput.value, true));

      const numWrap = document.createElement("div");
      numWrap.className = "param-num-wrap";
      numWrap.appendChild(numInput);
      if (unit) {
        const u = document.createElement("span");
        u.className = "param-unit";
        u.textContent = unit;
        numWrap.appendChild(u);
      }

      if (compact) {
        const label = document.createElement("div");
        label.className = "quick-param-label";
        label.title = p.label || p.name;
        label.innerHTML = `<code>${escapeHtml(p.name)}</code>`;
        row.appendChild(label);
        row.appendChild(rangeInput);
        row.appendChild(numWrap);
      } else {
        const top = document.createElement("div");
        top.className = "param-card-top";
        top.innerHTML = `
          <div class="param-card-title">
            <code>${escapeHtml(p.name)}</code>
            <span>${escapeHtml(p.label || "")}</span>
          </div>
          <span class="param-card-meta">${escapeHtml(p.kind)}${p.bounded ? ` · ${fmtNum(min)}..${fmtNum(max)}${unit ? " " + unit : ""}` : ""}</span>
        `;
        const controls = document.createElement("div");
        controls.className = "quick-param-row";
        controls.style.gridTemplateColumns = "1fr 92px";
        controls.appendChild(rangeInput);
        controls.appendChild(numWrap);
        row.appendChild(top);
        row.appendChild(controls);
      }
      container.appendChild(row);
    }
  };

  bindControl(els.quickParamsList, true);
  bindControl(els.paramsContainer, false);
}

function renderInspector(report, elapsedMs) {
  state.lastReport = report;
  state.errorLines.clear();
  state.warnLines.clear();

  const errors = report.errors || [];
  const warnings = report.warnings || [];
  for (const e of errors) if (typeof e.line === "number") state.errorLines.add(e.line);
  for (const w of warnings) if (typeof w.line === "number") state.warnLines.add(w.line);
  updateEditorPresentation();

  // Diagnostics badge & list
  const diagTotal = errors.length + warnings.length;
  els.diagBadge.textContent = String(diagTotal);
  els.diagBadge.className = `tab-count ${errors.length > 0 ? "has-error" : ""}`;

  if (diagTotal === 0) {
    els.diagnosticsList.innerHTML = `<div class="empty-state">No syntax, modeling, or tessellation diagnostics.</div>`;
  } else {
    els.diagnosticsList.innerHTML = "";
    for (const e of errors) {
      const div = document.createElement("div");
      div.className = "diag-item diag-error";
      const locBtn = typeof e.line === "number"
        ? `<button class="diag-loc" data-jump-line="${e.line}" data-jump-col="${e.column || 1}">Line ${e.line}:${e.column || 1}</button>`
        : "";
      let nearestHtml = "";
      if (Array.isArray(e.nearest) && e.nearest.length > 0) {
        const rows = e.nearest.slice(0, 3).map((n) => {
          const pt = (n.point_mm || []).map((x) => fmtNum(x, 2)).join(", ");
          return `${n.kind} #${n.id} (${n.curve_kind || n.surface_kind}) at [${pt}] — Δ ${fmtNum(n.distance_mm, 3)} mm`;
        });
        nearestHtml = `<div class="diag-nearest">Nearest B-rep witnesses:<br>${rows.map(escapeHtml).join("<br>")}</div>`;
      }
      div.innerHTML = `
        <div class="diag-head">
          <span class="badge-fail">${escapeHtml((e.kind || "error").toUpperCase())}</span>
          ${locBtn}
          <span>${escapeHtml(e.message)}</span>
        </div>
        ${e.hint ? `<div class="diag-hint">Hint: ${escapeHtml(e.hint)}</div>` : ""}
        ${nearestHtml}
      `;
      els.diagnosticsList.appendChild(div);
    }
    for (const w of warnings) {
      const div = document.createElement("div");
      div.className = "diag-item diag-warn";
      const locBtn = typeof w.line === "number"
        ? `<button class="diag-loc" data-jump-line="${w.line}" data-jump-col="${w.column || 1}">Line ${w.line}:${w.column || 1}</button>`
        : "";
      div.innerHTML = `
        <div class="diag-head">
          <span class="pill" style="background:var(--warn-soft);color:var(--warn)">WARN</span>
          ${locBtn}
          <span>${escapeHtml(w.message)}</span>
        </div>
      `;
      els.diagnosticsList.appendChild(div);
    }
    els.diagnosticsList.querySelectorAll("[data-jump-line]").forEach((btn) => {
      btn.addEventListener("click", () => {
        jumpToLine(Number(btn.dataset.jumpLine), Number(btn.dataset.jumpCol));
      });
    });
  }

  if (!report.ok) {
    els.btnExportStep.disabled = true;
    els.btnPreviewStep.disabled = true;
    els.cacheBadge.classList.add("hidden");
    setStatus("error", `Error (${errors.length})`);
    els.vpErrorBanner.classList.remove("hidden");
    const first = errors[0];
    const where = typeof first?.line === "number" ? `Line ${first.line}:${first.column || 1} — ` : "";
    els.vpErrorBanner.textContent = `${where}${first?.message || "Compilation failed"}${first?.hint ? ` (${first.hint})` : ""}`;
    return;
  }

  els.vpErrorBanner.classList.add("hidden");
  els.btnExportStep.disabled = false;
  els.btnPreviewStep.disabled = false;
  state.lastStepName = report.name || "part";

  const checks = report.checks || [];
  const failedChecks = checks.filter((c) => !c.passed);

  els.pdVersionPill.textContent = `Partdown ${report.partdown_version || 2}`;
  els.btnExportStep.textContent = "Export STEP";

  if (failedChecks.length > 0) {
    setStatus("warn", `${failedChecks.length} check failed · ${fmtNum(elapsedMs, 0)} ms`);
  } else if (warnings.length > 0) {
    setStatus("warn", `Compiled (${warnings.length} warn) · ${fmtNum(elapsedMs, 0)} ms`);
  } else {
    setStatus("ok", `Compiled · ${fmtNum(elapsedMs, 0)} ms`);
  }

  // Incremental cache badge
  const cache = report.cache;
  if (cache && cache.reused_steps > 0) {
    els.cacheBadge.textContent = `Cache: ${cache.reused_steps}/${cache.total_steps} steps reused`;
    els.cacheBadge.classList.remove("hidden");
  } else if (cache && cache.total_steps > 0) {
    els.cacheBadge.textContent = `Built ${cache.executed_steps}/${cache.total_steps} steps`;
    els.cacheBadge.classList.remove("hidden");
  } else {
    els.cacheBadge.classList.add("hidden");
  }

  const dims = report.dimensions_mm || [0, 0, 0];
  const c = report.centroid_mm || [0, 0, 0];
  const volMm3 = report.volume_mm3 || 0;
  const volCm3 = volMm3 / 1000;
  const topo = report.topology || {};
  const meshInfo = report.mesh || {};

  els.hudDims.textContent = `${report.name}  ·  ${fmtNum(dims[0], 2)} × ${fmtNum(dims[1], 2)} × ${fmtNum(dims[2], 2)} mm`;

  const cards = [
    {
      label: "Bounding Size (X × Y × Z)",
      value: `${fmtNum(dims[0], 2)} × ${fmtNum(dims[1], 2)} × ${fmtNum(dims[2], 2)} mm`,
      sub: `Min [${(report.bbox_min_mm || []).map((x) => fmtNum(x, 1)).join(", ")}]`,
    },
    {
      label: "Volume",
      value: `${fmtNum(volMm3, 1)} mm³`,
      sub: `${fmtNum(volCm3, 3)} cm³`,
    },
    {
      label: "Material & Mass",
      value: report.mass_g != null ? `${fmtNum(report.mass_g, 2)} g` : "Not specified",
      sub: report.material?.name
        ? `${report.material.name}${report.material.density_kg_m3 ? ` (${fmtNum(report.material.density_kg_m3, 0)} kg/m³)` : ""}`
        : "Declare material (...) for mass",
    },
    {
      label: "B-rep Topology",
      value: `${report.solids} solid · ${report.faces} faces`,
      sub: `Shells ${topo.shells ?? 0} · Genus ${topo.genus ?? 0} · Voids ${topo.voids ?? 0}`,
    },
    {
      label: "Centroid (mm)",
      value: `[${fmtNum(c[0], 2)}, ${fmtNum(c[1], 2)}, ${fmtNum(c[2], 2)}]`,
      sub: report.has_pmi
        ? "Browser: AP214 geometry (PMI via native CLI)"
        : "STEP schema: AP214",
    },
    {
      label: "Viewport Tessellation",
      value: `${(meshInfo.triangles || 0).toLocaleString()} tris`,
      sub: `${(meshInfo.edge_segments || 0).toLocaleString()} B-rep edge segs`,
    },
  ];

  els.metricsGrid.innerHTML = cards
    .map(
      (card) => `
      <div class="metric-card">
        <div class="metric-label">${escapeHtml(card.label)}</div>
        <div class="metric-value">${escapeHtml(card.value)}</div>
        <div class="metric-sub">${escapeHtml(card.sub)}</div>
      </div>`
    )
    .join("");

  // Checks, PMI & Frames panel
  const pmi = report.pmi || { datums: [], fits: [], position: null };
  const frames = report.frames || [];
  const badgeCount = checks.length + pmi.datums.length + pmi.fits.length + (pmi.position ? 1 : 0) + frames.length;
  els.checksBadge.textContent = String(badgeCount);
  els.checksBadge.className = `tab-count ${failedChecks.length > 0 ? "has-error" : checks.length > 0 ? "has-ok" : ""}`;

  const checksHtml = checks.length === 0
    ? `<div class="empty-state">No inline <code>check</code> statements declared.</div>`
    : checks
        .map(
          (ch) => `
        <div class="check-row">
          <div>
            <strong>${escapeHtml(ch.name)}</strong>
            <div style="font-size:11px;color:var(--text-muted)">${escapeHtml(ch.detail)}</div>
          </div>
          <span class="${ch.passed ? "badge-pass" : "badge-fail"}">${ch.passed ? "PASS" : "FAIL"}</span>
        </div>`
        )
        .join("");

  const pmiRows = [];
  for (const d of pmi.datums || []) {
    pmiRows.push(`<div class="pmi-row"><span>Datum <strong>${escapeHtml(d.name)}</strong></span><code>${escapeHtml(d.feature)}.${escapeHtml(d.cap)}</code></div>`);
  }
  for (const f of pmi.fits || []) {
    pmiRows.push(`<div class="pmi-row"><span>Fit <strong>${escapeHtml(f.name)}</strong> (${f.internal ? "hole" : "shaft"})</span><code>Ø${fmtNum(f.diameter_mm, 2)} ${escapeHtml(f.class)}</code></div>`);
  }
  if (pmi.position) {
    const p = pmi.position;
    pmiRows.push(`<div class="pmi-row"><span>Position <strong>${escapeHtml(p.name)}</strong></span><code>Ø${fmtNum(p.diameter_mm, 3)} | ${escapeHtml(p.datum || "?")}</code></div>`);
  }
  const pmiHtml = pmiRows.length > 0
    ? pmiRows.join("") +
      `<div class="empty-state" style="margin-top:6px">Browser export writes AP214 geometry; use the native <code>partup</code> CLI to embed AP242 semantic PMI.</div>`
    : `<div class="empty-state">No AP242 datums or tolerances declared.</div>`;

  const framesHtml = frames.length === 0
    ? `<div class="empty-state">No named <code>frame</code> declarations.</div>`
    : frames
        .map(
          (f) => `
        <div class="frame-row">
          <strong>${escapeHtml(f.name)}</strong>
          <code>[${f.origin.map((x) => fmtNum(x, 1)).join(", ")}]</code>
        </div>`
        )
        .join("");

  els.checksPmiContent.innerHTML = `
    <div class="info-section">
      <h4>Design Checks (${checks.length})</h4>
      ${checksHtml}
    </div>
    <div class="info-section">
      <h4>AP242 Semantic PMI</h4>
      ${pmiHtml}
    </div>
    <div class="info-section">
      <h4>Named Frames (${frames.length})</h4>
      ${framesHtml}
    </div>
  `;

  renderParameters(report.parameters);
}

// Worker messages
worker.onmessage = (event) => {
  const msg = event.data;
  if (!msg) return;

  if (msg.type === "ready") {
    state.workerReady = true;
    els.versionBadge.textContent = `PartUp v${msg.version} · WASM`;
    if (state.pendingCompile) {
      const next = state.pendingCompile;
      state.pendingCompile = null;
      dispatchCompile(next);
    } else {
      requestCompile({ autoFit: true });
    }
    return;
  }

  if (msg.type === "compiled") {
    state.compiling = false;
    const { report, elapsedMs, positions, normals, indices, edges } = msg;
    renderInspector(report, elapsedMs);
    if (report.ok) {
      const autoFit = state.autoFitNext;
      state.autoFitNext = false;
      viewport.setModel({
        positions,
        normals,
        indices,
        edges,
        bboxMin: report.bbox_min_mm,
        bboxMax: report.bbox_max_mm,
        color: report.color,
        frames: report.frames,
        autoFit,
      });
      updateClipReadout();
    }
    if (state.pendingCompile) {
      const next = state.pendingCompile;
      state.pendingCompile = null;
      dispatchCompile(next);
    }
    return;
  }

  if (msg.type === "step") {
    state.lastStepText = msg.step;
    const pmiNote = state.lastReport?.has_pmi
      ? " · geometry-only in browser (use native CLI for AP242 PMI)"
      : "";
    if (msg.action === "preview") {
      const lines = msg.step.split("\n").length;
      const kb = (new Blob([msg.step]).size / 1024).toFixed(1);
      els.stepModalTitle.textContent = `${state.lastStepName} — ISO 10303-21 STEP`;
      els.stepModalMeta.textContent = `AP214 · ${kb} KB · ${lines.toLocaleString()} lines · exported in ${fmtNum(msg.elapsedMs, 1)} ms${pmiNote}`;
      els.stepPreviewCode.textContent = msg.step;
      els.stepModal.classList.remove("hidden");
    } else {
      downloadStepText(msg.step, state.lastStepName);
    }
    return;
  }

  if (msg.type === "error") {
    state.compiling = false;
    setStatus("error", "WASM error");
    els.vpErrorBanner.classList.remove("hidden");
    els.vpErrorBanner.textContent = msg.message;
  }
};

worker.onerror = (err) => {
  setStatus("error", "Worker failed to load");
  els.vpErrorBanner.classList.remove("hidden");
  els.vpErrorBanner.textContent = `Could not initialize PartUp WebAssembly worker (${err.message || "check that web/pkg/partup_wasm.js is built via ./web/build.sh"}).`;
};

// Populate examples dropdown grouped by category
function initExamples() {
  const byCat = new Map();
  for (const ex of EXAMPLES) {
    if (!byCat.has(ex.category)) byCat.set(ex.category, []);
    byCat.get(ex.category).push(ex);
  }
  els.exampleSelect.innerHTML = "";
  for (const [cat, items] of byCat) {
    const group = document.createElement("optgroup");
    group.label = cat;
    for (const ex of items) {
      const opt = document.createElement("option");
      opt.value = ex.id;
      opt.textContent = ex.title;
      group.appendChild(opt);
    }
    els.exampleSelect.appendChild(group);
  }
}

function loadExample(id) {
  const ex = EXAMPLES.find((item) => item.id === id) || EXAMPLES[0];
  state.activeExampleId = ex.id;
  state.overrides = {};
  els.exampleSelect.value = ex.id;
  els.exampleTitle.textContent = ex.title;
  els.exampleSubtitle.textContent = ex.subtitle;
  els.editorInput.value = ex.source;
  updateEditorPresentation();
  requestCompile({ autoFit: true });
}

function initLanguageGuide() {
  els.guideContainer.innerHTML = "";
  for (const card of SYNTAX_CARDS) {
    const el = document.createElement("div");
    el.className = "guide-card";
    el.innerHTML = `
      <div class="guide-card-head">
        <h4>${escapeHtml(card.title)}</h4>
        <button class="btn btn-sm btn-accent" type="button">Insert</button>
      </div>
      <p>${escapeHtml(card.desc)}</p>
      <pre>${highlightPartdown(card.snippet)}</pre>
    `;
    el.querySelector("button").addEventListener("click", () => {
      const input = els.editorInput;
      const start = input.selectionStart ?? input.value.length;
      const end = input.selectionEnd ?? start;
      const before = input.value.slice(0, start);
      const after = input.value.slice(end);
      input.value = before + "\n" + card.snippet + "\n" + after;
      activateLeftTab("code");
      updateEditorPresentation();
      scheduleAutoCompile(120);
    });
    els.guideContainer.appendChild(el);
  }
}

// Tabs
function activateLeftTab(name) {
  document.querySelectorAll("[data-left-tab]").forEach((btn) => {
    const active = btn.dataset.leftTab === name;
    btn.classList.toggle("active", active);
    btn.setAttribute("aria-selected", String(active));
  });
  document.querySelectorAll(".left-panel").forEach((p) => p.classList.remove("active"));
  document.getElementById(`panel-${name}`)?.classList.add("active");
}

document.querySelectorAll("[data-left-tab]").forEach((btn) => {
  btn.addEventListener("click", () => activateLeftTab(btn.dataset.leftTab));
});

document.querySelectorAll("[data-insp-tab]").forEach((btn) => {
  btn.addEventListener("click", () => {
    const name = btn.dataset.inspTab;
    document.querySelectorAll("[data-insp-tab]").forEach((b) => {
      b.classList.toggle("active", b.dataset.inspTab === name);
    });
    document.querySelectorAll(".insp-panel").forEach((p) => p.classList.remove("active"));
    document.getElementById(`insp-${name}`)?.classList.add("active");
  });
});

// Editor interactions
els.editorInput.addEventListener("input", () => {
  updateEditorPresentation();
  scheduleAutoCompile(260);
});

els.editorInput.addEventListener("scroll", syncEditorScroll);

els.editorInput.addEventListener("keydown", (e) => {
  if ((e.metaKey || e.ctrlKey) && e.key === "Enter") {
    e.preventDefault();
    clearTimeout(state.debounceTimer);
    requestCompile({ autoFit: false });
    return;
  }
  if (e.key === "Tab") {
    e.preventDefault();
    const start = els.editorInput.selectionStart;
    const end = els.editorInput.selectionEnd;
    const v = els.editorInput.value;
    els.editorInput.value = v.slice(0, start) + "    " + v.slice(end);
    els.editorInput.selectionStart = els.editorInput.selectionEnd = start + 4;
    updateEditorPresentation();
    scheduleAutoCompile(260);
  }
});

els.btnCompile.addEventListener("click", () => {
  clearTimeout(state.debounceTimer);
  requestCompile({ autoFit: false });
});

els.exampleSelect.addEventListener("change", (e) => loadExample(e.target.value));

const resetOverrides = () => {
  state.overrides = {};
  requestCompile({ autoFit: false });
};
els.btnResetParams.addEventListener("click", resetOverrides);
els.btnResetParamsInline.addEventListener("click", resetOverrides);

// STEP Export & Preview
els.btnExportStep.addEventListener("click", () => {
  worker.postMessage({
    type: "export_step",
    id: state.nextRequestId++,
    action: "download",
  });
});

els.btnPreviewStep.addEventListener("click", () => {
  worker.postMessage({
    type: "export_step",
    id: state.nextRequestId++,
    action: "preview",
  });
});

const closeStepModal = () => els.stepModal.classList.add("hidden");
els.btnCloseStep.addEventListener("click", closeStepModal);
els.stepModalBackdrop.addEventListener("click", closeStepModal);
window.addEventListener("keydown", (e) => {
  if (e.key === "Escape" && !els.stepModal.classList.contains("hidden")) {
    closeStepModal();
  }
});

els.btnCopyStep.addEventListener("click", async () => {
  if (!state.lastStepText) return;
  try {
    await navigator.clipboard.writeText(state.lastStepText);
    els.btnCopyStep.textContent = "Copied!";
    setTimeout(() => { els.btnCopyStep.textContent = "Copy STEP"; }, 1400);
  } catch {
    els.btnCopyStep.textContent = "Copy failed";
  }
});

els.btnDownloadStepModal.addEventListener("click", () => {
  if (!state.lastStepText) return;
  downloadStepText(state.lastStepText, state.lastStepName);
});

// Viewport controls
document.querySelectorAll("[data-mode]").forEach((btn) => {
  btn.addEventListener("click", () => {
    document.querySelectorAll("[data-mode]").forEach((b) => b.classList.toggle("active", b === btn));
    viewport.setMode(btn.dataset.mode);
  });
});

document.querySelectorAll("[data-view]").forEach((btn) => {
  btn.addEventListener("click", () => viewport.setViewPreset(btn.dataset.view));
});

els.btnOrtho.addEventListener("click", () => {
  const next = !viewport.orthographic;
  viewport.setOrthographic(next);
  els.btnOrtho.classList.toggle("active", next);
  els.btnOrtho.textContent = next ? "Ortho" : "Persp";
});

els.btnGrid.addEventListener("click", () => {
  const next = !viewport.showGrid;
  viewport.setShowGrid(next);
  els.btnGrid.classList.toggle("active", next);
});

els.btnBbox.addEventListener("click", () => {
  const next = !viewport.showBbox;
  viewport.setShowBbox(next);
  els.btnBbox.classList.toggle("active", next);
});

els.btnFrames.addEventListener("click", () => {
  const next = !viewport.showFrames;
  viewport.setShowFrames(next);
  els.btnFrames.classList.toggle("active", next);
});

els.btnColor.addEventListener("click", () => {
  const next = !viewport.usePartColor;
  viewport.setUsePartColor(next);
  els.btnColor.classList.toggle("active", next);
});

// Section clip plane controls
document.querySelectorAll("[data-clip]").forEach((btn) => {
  btn.addEventListener("click", () => {
    document.querySelectorAll("[data-clip]").forEach((b) => b.classList.toggle("active", b === btn));
    state.clipAxis = Number(btn.dataset.clip);
    viewport.setClip(state.clipAxis, state.clipFraction, state.clipSign);
    updateClipReadout();
  });
});

els.clipSlider.addEventListener("input", () => {
  state.clipFraction = Number(els.clipSlider.value);
  viewport.setClip(state.clipAxis, state.clipFraction, state.clipSign);
  updateClipReadout();
});

els.btnClipFlip.addEventListener("click", () => {
  state.clipSign = -state.clipSign;
  viewport.setClip(state.clipAxis, state.clipFraction, state.clipSign);
  updateClipReadout();
});

// Draggable split pane
{
  let dragging = false;
  els.splitter.addEventListener("pointerdown", (e) => {
    dragging = true;
    els.splitter.classList.add("dragging");
    els.splitter.setPointerCapture(e.pointerId);
  });
  els.splitter.addEventListener("pointermove", (e) => {
    if (!dragging) return;
    const rect = els.workspace.getBoundingClientRect();
    const pct = ((e.clientX - rect.left) / rect.width) * 100;
    els.paneLeft.style.width = `${Math.max(24, Math.min(68, pct))}%`;
  });
  const stop = (e) => {
    dragging = false;
    els.splitter.classList.remove("dragging");
    if (els.splitter.hasPointerCapture(e.pointerId)) {
      els.splitter.releasePointerCapture(e.pointerId);
    }
  };
  els.splitter.addEventListener("pointerup", stop);
  els.splitter.addEventListener("pointercancel", stop);
}

// Boot
initExamples();
initLanguageGuide();
loadExample(EXAMPLES[0].id);
worker.postMessage({ type: "init" });
