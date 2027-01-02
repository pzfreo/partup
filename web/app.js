import { EXAMPLES, SYNTAX_CARDS } from "./examples.js";
import { highlightPartdown } from "./highlighter.js";
import { decodeCodeHash, encodeCodeHash, extractPartTitle } from "./share.js";
import { CadViewport } from "./viewport.js";
import { initWebMcp } from "./webmcp.js";

const els = {
  versionBadge: document.getElementById("version-badge"),
  exampleSelect: document.getElementById("example-select"),
  exampleTitle: document.getElementById("example-title"),
  exampleSubtitle: document.getElementById("example-subtitle"),
  pdVersionPill: document.getElementById("pd-version-pill"),
  statusPill: document.getElementById("status-pill"),
  statusText: document.getElementById("status-text"),
  cacheBadge: document.getElementById("cache-badge"),
  btnShareLink: document.getElementById("btn-share-link"),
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
  btnWebMcp: document.getElementById("btn-webmcp"),
  webmcpLabel: document.getElementById("webmcp-label"),
  webmcpModal: document.getElementById("webmcp-modal"),
  webmcpModalBackdrop: document.getElementById("webmcp-modal-backdrop"),
  webmcpModalMeta: document.getElementById("webmcp-modal-meta"),
  webmcpToolsList: document.getElementById("webmcp-tools-list"),
  webmcpTestTool: document.getElementById("webmcp-test-tool"),
  webmcpTestArgs: document.getElementById("webmcp-test-args"),
  btnWebMcpRun: document.getElementById("btn-webmcp-run"),
  webmcpTestStatus: document.getElementById("webmcp-test-status"),
  webmcpTestOutput: document.getElementById("webmcp-test-output"),
  webmcpLogList: document.getElementById("webmcp-log-list"),
  btnCloseWebMcp: document.getElementById("btn-close-webmcp"),
  splitter: document.getElementById("splitter"),
  paneLeft: document.getElementById("pane-left"),
  workspace: document.getElementById("workspace"),
};

const state = {
  worker: null,
  workerReady: false,
  readyWaiters: [],
  compiling: false,
  pendingCompile: null,
  compileWaiters: new Map(),
  compileAutoFit: new Map(),
  stepWaiters: new Map(),
  cacheWaiters: new Map(),
  nextRequestId: 1,
  activeExampleId: EXAMPLES[0].id,
  overrides: {},
  paramSchemaKey: "",
  draggingParam: null,
  lastReport: null,
  lastStepText: null,
  lastStepName: "part",
  errorLines: new Set(),
  warnLines: new Set(),
  clipAxis: 0,
  clipFraction: 0.5,
  clipSign: 1,
  debounceTimer: null,
  dirtySource: false,
  initialSourceLoaded: false,
  hashLoadSeq: 0,
  hashDecodeWarning: null,
  webmcp: null,
  webglError: null,
};

let viewport = null;
try {
  viewport = new CadViewport(els.glCanvas, els.gizmoCanvas, {
    onContextChange: (restored) => {
      if (!restored) {
        els.vpErrorBanner.classList.remove("hidden");
        els.vpErrorBanner.textContent = "WebGL2 context was lost. Waiting for browser GPU recovery…";
      } else if (state.lastReport?.ok) {
        els.vpErrorBanner.classList.add("hidden");
      }
    },
  });
} catch (err) {
  state.webglError = err instanceof Error ? err.message : String(err);
  els.vpErrorBanner.classList.remove("hidden");
  els.vpErrorBanner.textContent = `${state.webglError} Editor, WASM compilation, metrics, STEP export, and WebMCP remain available.`;
}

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
    case "Volume": return "mm³";
    default: return "";
  }
}

function boundsForParam(p) {
  if (p.bounded) {
    return [p.range[0], p.range[1]];
  }
  if (p.kind === "Ratio") {
    if (p.default >= 0 && p.default <= 1) return [0, 1];
    return [0, Math.max(2, Math.abs(p.default) * 2)];
  }
  if (p.kind === "Angle") {
    return [Math.min(-180, p.default - 90), Math.max(180, p.default + 90)];
  }
  const mag = Math.max(Math.abs(p.default || 10), 10);
  const lo = p.default >= 0 ? Math.max(0, p.default - mag) : p.default - mag;
  const hi = p.default + mag;
  return [lo, hi];
}

function stepForParam(p, min, max) {
  if (p.kind === "Count") return 1;
  const span = Math.abs(max - min);
  if (span <= 2) return 0.05;
  if (span <= 10) return 0.1;
  if (span <= 50) return 0.5;
  return 1;
}

function setStatus(kind, text) {
  els.statusPill.className = `status-pill status-${kind}`;
  els.statusText.textContent = text;
}

/**
 * Extract declared `param <name>` identifiers from Partdown source so stale
 * overrides from a previous design are pruned on freeform editor edits.
 */
function declaredParamNames(source) {
  const names = new Set();
  const re = /^\s*param\s+([A-Za-z_][A-Za-z0-9_]*)\b/gm;
  let m;
  while ((m = re.exec(source)) !== null) {
    names.add(m[1]);
  }
  return names;
}

function pruneStaleOverridesForSource(source) {
  const keys = Object.keys(state.overrides);
  if (keys.length === 0) return;
  const declared = declaredParamNames(source);
  for (const key of keys) {
    if (!declared.has(key)) {
      delete state.overrides[key];
    }
  }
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

function waitForWorkerReady() {
  if (state.workerReady) return Promise.resolve();
  return new Promise((resolve, reject) => state.readyWaiters.push({ resolve, reject }));
}

function failAllPendingWorkerRequests(message) {
  for (const w of state.readyWaiters.splice(0)) w.reject(new Error(message));
  for (const waiters of state.compileWaiters.values()) {
    for (const resolve of waiters) {
      resolve({ ok: false, errors: [{ kind: "runtime", message }] });
    }
  }
  state.compileWaiters.clear();
  state.compileAutoFit.clear();
  if (state.pendingCompile?.waiters?.length) {
    for (const resolve of state.pendingCompile.waiters) {
      resolve({ ok: false, errors: [{ kind: "runtime", message }] });
    }
  }
  state.pendingCompile = null;
  for (const w of state.stepWaiters.values()) w.reject(new Error(message));
  state.stepWaiters.clear();
  for (const resolve of state.cacheWaiters.values()) {
    resolve({ ok: false, error: message });
  }
  state.cacheWaiters.clear();
  state.compiling = false;
}

function spawnWorker() {
  if (state.worker) {
    try {
      state.worker.terminate();
    } catch {
      // Ignore already-terminated worker.
    }
  }
  state.workerReady = false;
  state.compiling = false;

  const w = new Worker(new URL("./worker.js", import.meta.url), { type: "module" });
  state.worker = w;

  w.onmessage = (event) => {
    if (w !== state.worker) return;
    handleWorkerMessage(event.data);
  };

  w.onerror = (err) => {
    if (w !== state.worker) return;
    const message = `Could not initialize PartUp WebAssembly worker (${err.message || "check that web/pkg/partup_wasm.js is built via ./web/build.sh"}).`;
    setStatus("error", "Worker failed");
    els.vpErrorBanner.classList.remove("hidden");
    els.vpErrorBanner.textContent = message;
    failAllPendingWorkerRequests(message);
  };

  w.postMessage({ type: "init" });
}

function drainPendingCompile() {
  if (!state.workerReady || state.compiling || !state.pendingCompile) return;
  const next = state.pendingCompile;
  state.pendingCompile = null;
  dispatchCompile(next);
}

function requestCompile({ autoFit = false, resolve = null } = {}) {
  state.dirtySource = false;
  const payload = {
    source: els.editorInput.value,
    overridesJson: JSON.stringify(state.overrides),
    autoFit: Boolean(autoFit),
    waiters: resolve ? [resolve] : [],
  };
  if (!state.workerReady || state.compiling) {
    if (state.pendingCompile) {
      payload.autoFit = state.pendingCompile.autoFit || payload.autoFit;
      if (state.pendingCompile.waiters.length > 0) {
        payload.waiters = [...state.pendingCompile.waiters, ...payload.waiters];
      }
    }
    state.pendingCompile = payload;
    return;
  }
  dispatchCompile(payload);
}

function dispatchCompile(payload) {
  state.compiling = true;
  const id = state.nextRequestId++;
  state.compileAutoFit.set(id, Boolean(payload.autoFit));
  if (payload.waiters && payload.waiters.length > 0) {
    state.compileWaiters.set(id, payload.waiters);
  }
  setStatus("loading", "Compiling B-rep…");
  state.worker.postMessage({
    type: "compile",
    id,
    source: payload.source,
    overridesJson: payload.overridesJson,
  });
}

function compileAndWait({ autoFit = false } = {}) {
  return new Promise((resolve) => {
    requestCompile({ autoFit, resolve });
  });
}

async function flushPendingEditsIfNeeded() {
  if (state.debounceTimer) {
    clearTimeout(state.debounceTimer);
    state.debounceTimer = null;
  }
  if (state.dirtySource || state.compiling || state.pendingCompile) {
    return compileAndWait({ autoFit: false });
  }
  return state.lastReport;
}

async function exportStepAndWait() {
  await waitForWorkerReady();
  await flushPendingEditsIfNeeded();
  const id = state.nextRequestId++;
  return new Promise((resolve, reject) => {
    state.stepWaiters.set(id, { resolve, reject });
    state.worker.postMessage({
      type: "export_step",
      id,
      action: "programmatic",
    });
  });
}

async function clearCacheAndWait() {
  await waitForWorkerReady();
  const id = state.nextRequestId++;
  return new Promise((resolve) => {
    state.cacheWaiters.set(id, resolve);
    state.worker.postMessage({ type: "clear_cache", id });
  });
}

function scheduleAutoCompile(delayMs = 240) {
  state.dirtySource = true;
  if (!els.autoCompile.checked) return;
  clearTimeout(state.debounceTimer);
  state.debounceTimer = setTimeout(() => {
    state.debounceTimer = null;
    requestCompile({ autoFit: false });
  }, delayMs);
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
  const mm = viewport ? viewport.getClipWorldOffset() : 0;
  els.clipReadout.textContent = `${axisName} ${op} ${fmtNum(mm, 1)} mm`;
}

function parameterSchemaKey(list) {
  return list
    .map((p) => {
      const [min, max] = boundsForParam(p);
      return `${p.name}|${p.kind}|${p.bounded ? 1 : 0}|${min}|${max}|${p.label || ""}`;
    })
    .join(";");
}

function syncParameterValuesInPlace(list) {
  for (const p of list) {
    const val = state.overrides[p.name] ?? p.value;
    const escaped = CSS.escape(p.name);
    document.querySelectorAll(`[data-param-range="${escaped}"]`).forEach((el) => {
      if (state.draggingParam === p.name && el === document.activeElement) return;
      if (state.draggingParam !== p.name) {
        el.value = String(val);
      }
    });
    document.querySelectorAll(`[data-param-num="${escaped}"]`).forEach((el) => {
      if (el !== document.activeElement) {
        el.value = fmtNum(val, p.kind === "Count" ? 0 : 2);
      }
    });
  }
}

function renderParameters(params) {
  const list = Array.isArray(params) ? params : [];
  els.paramCountBadge.textContent = String(list.length);

  if (list.length === 0) {
    state.paramSchemaKey = "";
    els.quickParams.classList.add("hidden");
    els.paramsContainer.innerHTML = `<div class="empty-state">This part declares no <code>param</code> inputs. Add <code>param w: length = 40 in 20..80</code> to create live controls.</div>`;
    return;
  }

  els.quickParams.classList.remove("hidden");

  // Reconcile in place when the parameter schema is unchanged so active slider
  // drags and focused numeric inputs never lose pointer capture or focus.
  const nextKey = parameterSchemaKey(list);
  if (nextKey === state.paramSchemaKey) {
    syncParameterValuesInPlace(list);
    return;
  }
  state.paramSchemaKey = nextKey;

  const bindControl = (container, compact) => {
    container.innerHTML = "";
    for (const p of list) {
      const unit = unitForParamKind(p.kind);
      const [min, max] = boundsForParam(p);
      const step = stepForParam(p, min, max);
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
        const escaped = CSS.escape(p.name);
        document.querySelectorAll(`[data-param-range="${escaped}"]`).forEach((el) => {
          if (el !== rangeInput) el.value = String(num);
        });
        document.querySelectorAll(`[data-param-num="${escaped}"]`).forEach((el) => {
          if (el !== document.activeElement) {
            el.value = fmtNum(num, p.kind === "Count" ? 0 : 2);
          }
        });
        if (immediate) {
          clearTimeout(state.debounceTimer);
          state.debounceTimer = null;
          requestCompile({ autoFit: false });
        } else {
          scheduleAutoCompile(45);
        }
      };

      rangeInput.dataset.paramRange = p.name;
      numInput.dataset.paramNum = p.name;
      rangeInput.addEventListener("pointerdown", () => { state.draggingParam = p.name; });
      const endDrag = () => {
        if (state.draggingParam === p.name) state.draggingParam = null;
      };
      rangeInput.addEventListener("pointerup", endDrag);
      rangeInput.addEventListener("pointercancel", endDrag);
      rangeInput.addEventListener("blur", endDrag);
      rangeInput.addEventListener("input", () => applyValue(rangeInput.value, false));
      rangeInput.addEventListener("change", () => {
        endDrag();
        applyValue(rangeInput.value, true);
      });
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

  if (state.hashDecodeWarning) {
    els.vpErrorBanner.classList.remove("hidden");
    els.vpErrorBanner.textContent = state.hashDecodeWarning;
  } else if (!state.webglError && (!viewport || !viewport.contextLost)) {
    els.vpErrorBanner.classList.add("hidden");
  }
  els.btnExportStep.disabled = false;
  els.btnPreviewStep.disabled = false;
  state.lastStepName = report.name || "part";

  const checks = report.checks || [];
  const failedChecks = checks.filter((c) => !c.passed);

  els.pdVersionPill.textContent = `Partdown ${report.partdown_version || 2}`;
  els.btnExportStep.textContent = "Export STEP";

  if (state.hashDecodeWarning) {
    setStatus("warn", "Invalid shared link");
  } else if (failedChecks.length > 0) {
    setStatus("warn", `${failedChecks.length} check failed · ${fmtNum(elapsedMs, 0)} ms`);
  } else if (warnings.length > 0) {
    setStatus("warn", `Compiled (${warnings.length} warn) · ${fmtNum(elapsedMs, 0)} ms`);
  } else {
    setStatus("ok", `Compiled · ${fmtNum(elapsedMs, 0)} ms`);
  }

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

function handleWorkerMessage(msg) {
  if (!msg) return;

  if (msg.type === "ready") {
    state.workerReady = true;
    els.versionBadge.textContent = `PartUp v${msg.version} · WASM`;
    for (const w of state.readyWaiters.splice(0)) w.resolve();
    if (state.pendingCompile) {
      drainPendingCompile();
    } else if (state.initialSourceLoaded) {
      requestCompile({ autoFit: true });
    }
    return;
  }

  if (msg.type === "cache_cleared") {
    const resolve = state.cacheWaiters.get(msg.id);
    if (resolve) {
      state.cacheWaiters.delete(msg.id);
      resolve({ ok: true, message: "Incremental B-rep cache cleared." });
    }
    return;
  }

  if (msg.type === "compiled") {
    state.compiling = false;
    const autoFit = Boolean(state.compileAutoFit.get(msg.id));
    state.compileAutoFit.delete(msg.id);

    const { report, elapsedMs, positions, normals, indices, edges } = msg;
    renderInspector(report, elapsedMs);
    if (report.ok && viewport) {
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

    const waiters = state.compileWaiters.get(msg.id);
    if (waiters) {
      state.compileWaiters.delete(msg.id);
      for (const resolve of waiters) {
        resolve({ ...report, compile_ms: Number(elapsedMs.toFixed(1)) });
      }
    }
    drainPendingCompile();
    return;
  }

  if (msg.type === "step") {
    state.lastStepText = msg.step;
    const stepWaiter = state.stepWaiters.get(msg.id);
    if (stepWaiter) {
      state.stepWaiters.delete(msg.id);
      stepWaiter.resolve({ step: msg.step, elapsedMs: msg.elapsedMs });
      return;
    }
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
    if (msg.requestType === "export_step") {
      const stepWaiter = state.stepWaiters.get(msg.id);
      if (stepWaiter) {
        state.stepWaiters.delete(msg.id);
        stepWaiter.reject(new Error(msg.message));
      } else {
        els.vpErrorBanner.classList.remove("hidden");
        els.vpErrorBanner.textContent = `STEP export failed: ${msg.message}`;
      }
    } else if (msg.requestType === "clear_cache") {
      const resolve = state.cacheWaiters.get(msg.id);
      if (resolve) {
        state.cacheWaiters.delete(msg.id);
        resolve({ ok: false, error: msg.message });
      }
    } else {
      state.compiling = false;
      state.compileAutoFit.delete(msg.id);
      setStatus("error", "WASM error");
      els.vpErrorBanner.classList.remove("hidden");
      els.vpErrorBanner.textContent = msg.message;
      const waiters = state.compileWaiters.get(msg.id);
      if (waiters) {
        state.compileWaiters.delete(msg.id);
        for (const resolve of waiters) {
          resolve({ ok: false, errors: [{ kind: "runtime", message: msg.message }] });
        }
      }
    }

    // If a WASM panic poisoned linear memory, respawn a clean worker automatically.
    if (msg.trapped) {
      failAllPendingWorkerRequests(`WASM runtime trap recovered: ${msg.message}`);
      spawnWorker();
      return;
    }

    drainPendingCompile();
  }
}

// Populate examples dropdown grouped by category
function initExamples() {
  const byCat = new Map();
  for (const ex of EXAMPLES) {
    if (!byCat.has(ex.category)) byCat.set(ex.category, []);
    byCat.get(ex.category).push(ex);
  }
  els.exampleSelect.innerHTML = "";
  const customOpt = document.createElement("option");
  customOpt.value = "";
  customOpt.textContent = "Shared / Custom";
  customOpt.hidden = true;
  els.exampleSelect.appendChild(customOpt);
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

function loadExample(id, { preserveHashWarning = false } = {}) {
  const ex = EXAMPLES.find((item) => item.id === id) || EXAMPLES[0];
  state.hashLoadSeq++;
  if (!preserveHashWarning) {
    state.hashDecodeWarning = null;
  }
  state.activeExampleId = ex.id;
  state.overrides = {};
  state.paramSchemaKey = "";
  state.initialSourceLoaded = true;
  els.exampleSelect.value = ex.id;
  els.exampleTitle.textContent = ex.title;
  els.exampleSubtitle.textContent = ex.subtitle;
  els.editorInput.value = ex.source;
  updateEditorPresentation();
  clearTimeout(state.debounceTimer);
  state.debounceTimer = null;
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
      pruneStaleOverridesForSource(input.value);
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
      const active = b.dataset.inspTab === name;
      b.classList.toggle("active", active);
      b.setAttribute("aria-selected", String(active));
    });
    document.querySelectorAll(".insp-panel").forEach((p) => p.classList.remove("active"));
    document.getElementById(`insp-${name}`)?.classList.add("active");
  });
});

// Editor interactions
els.editorInput.addEventListener("input", () => {
  state.hashLoadSeq++;
  state.hashDecodeWarning = null;
  pruneStaleOverridesForSource(els.editorInput.value);
  updateEditorPresentation();
  scheduleAutoCompile(260);
});

els.editorInput.addEventListener("scroll", syncEditorScroll);

els.editorInput.addEventListener("keydown", (e) => {
  if ((e.metaKey || e.ctrlKey) && e.key === "Enter") {
    e.preventDefault();
    clearTimeout(state.debounceTimer);
    state.debounceTimer = null;
    pruneStaleOverridesForSource(els.editorInput.value);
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
    pruneStaleOverridesForSource(els.editorInput.value);
    updateEditorPresentation();
    scheduleAutoCompile(260);
  }
});

els.btnCompile.addEventListener("click", () => {
  clearTimeout(state.debounceTimer);
  state.debounceTimer = null;
  pruneStaleOverridesForSource(els.editorInput.value);
  requestCompile({ autoFit: false });
});

els.exampleSelect.addEventListener("change", (e) => loadExample(e.target.value));

const resetOverrides = () => {
  state.overrides = {};
  state.paramSchemaKey = "";
  clearTimeout(state.debounceTimer);
  state.debounceTimer = null;
  requestCompile({ autoFit: false });
};
els.btnResetParams.addEventListener("click", resetOverrides);
els.btnResetParamsInline.addEventListener("click", resetOverrides);

// STEP Export & Preview (flush any pending debounced edits first)
async function triggerStepUiAction(action) {
  try {
    const rep = await flushPendingEditsIfNeeded();
    if (!rep?.ok) return;
    await waitForWorkerReady();
    state.worker.postMessage({
      type: "export_step",
      id: state.nextRequestId++,
      action,
    });
  } catch (err) {
    els.vpErrorBanner.classList.remove("hidden");
    els.vpErrorBanner.textContent = err instanceof Error ? err.message : String(err);
  }
}

els.btnExportStep.addEventListener("click", () => triggerStepUiAction("download"));
els.btnPreviewStep.addEventListener("click", () => triggerStepUiAction("preview"));

const closeStepModal = () => els.stepModal.classList.add("hidden");
const closeWebMcpModal = () => els.webmcpModal.classList.add("hidden");
els.btnCloseStep.addEventListener("click", closeStepModal);
els.stepModalBackdrop.addEventListener("click", closeStepModal);
els.btnCloseWebMcp.addEventListener("click", closeWebMcpModal);
els.webmcpModalBackdrop.addEventListener("click", closeWebMcpModal);
window.addEventListener("keydown", (e) => {
  if (e.key === "Escape") {
    if (!els.stepModal.classList.contains("hidden")) closeStepModal();
    if (!els.webmcpModal.classList.contains("hidden")) closeWebMcpModal();
  }
});

els.btnCopyStep.addEventListener("click", async () => {
  if (!state.lastStepText) return;
  try {
    await navigator.clipboard.writeText(state.lastStepText);
    els.btnCopyStep.textContent = "Copied!";
  } catch {
    els.btnCopyStep.textContent = "Copy failed";
  }
  setTimeout(() => { els.btnCopyStep.textContent = "Copy STEP"; }, 1400);
});

els.btnDownloadStepModal.addEventListener("click", () => {
  if (!state.lastStepText) return;
  downloadStepText(state.lastStepText, state.lastStepName);
});

// Viewport controls
document.querySelectorAll("[data-mode]").forEach((btn) => {
  btn.addEventListener("click", () => {
    document.querySelectorAll("[data-mode]").forEach((b) => b.classList.toggle("active", b === btn));
    viewport?.setMode(btn.dataset.mode);
  });
});

document.querySelectorAll("[data-view]").forEach((btn) => {
  btn.addEventListener("click", () => viewport?.setViewPreset(btn.dataset.view));
});

els.btnOrtho.addEventListener("click", () => {
  if (!viewport) return;
  const next = !viewport.orthographic;
  viewport.setOrthographic(next);
  els.btnOrtho.classList.toggle("active", next);
  els.btnOrtho.setAttribute("aria-pressed", String(next));
  els.btnOrtho.textContent = next ? "Ortho" : "Persp";
});

els.btnGrid.addEventListener("click", () => {
  if (!viewport) return;
  const next = !viewport.showGrid;
  viewport.setShowGrid(next);
  els.btnGrid.classList.toggle("active", next);
  els.btnGrid.setAttribute("aria-pressed", String(next));
});

els.btnBbox.addEventListener("click", () => {
  if (!viewport) return;
  const next = !viewport.showBbox;
  viewport.setShowBbox(next);
  els.btnBbox.classList.toggle("active", next);
  els.btnBbox.setAttribute("aria-pressed", String(next));
});

els.btnFrames.addEventListener("click", () => {
  if (!viewport) return;
  const next = !viewport.showFrames;
  viewport.setShowFrames(next);
  els.btnFrames.classList.toggle("active", next);
  els.btnFrames.setAttribute("aria-pressed", String(next));
});

els.btnColor.addEventListener("click", () => {
  if (!viewport) return;
  const next = !viewport.usePartColor;
  viewport.setUsePartColor(next);
  els.btnColor.classList.toggle("active", next);
  els.btnColor.setAttribute("aria-pressed", String(next));
});

// Section clip plane controls
document.querySelectorAll("[data-clip]").forEach((btn) => {
  btn.addEventListener("click", () => {
    document.querySelectorAll("[data-clip]").forEach((b) => b.classList.toggle("active", b === btn));
    state.clipAxis = Number(btn.dataset.clip);
    viewport?.setClip(state.clipAxis, state.clipFraction, state.clipSign);
    updateClipReadout();
  });
});

els.clipSlider.addEventListener("input", () => {
  state.clipFraction = Number(els.clipSlider.value);
  viewport?.setClip(state.clipAxis, state.clipFraction, state.clipSign);
  updateClipReadout();
});

els.btnClipFlip.addEventListener("click", () => {
  state.clipSign = -state.clipSign;
  viewport?.setClip(state.clipAxis, state.clipFraction, state.clipSign);
  updateClipReadout();
});

// Draggable split pane (uses CSS custom property so narrow-screen media queries stay intact)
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
    els.workspace.style.setProperty("--left-pane-width", `${Math.max(24, Math.min(68, pct))}%`);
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

// WebMCP bridge & inspector UI
function renderWebMcpActivity() {
  if (!state.webmcp) return;
  const entries = state.webmcp.getLog();
  if (entries.length === 0) {
    els.webmcpLogList.innerHTML = `<div class="empty-state">No tool calls recorded yet.</div>`;
    return;
  }
  els.webmcpLogList.innerHTML = entries
    .slice(0, 12)
    .map(
      (e) => `
      <div class="webmcp-log-item">
        <span><code>${escapeHtml(e.tool)}</code></span>
        <span class="${e.ok ? "badge-pass" : "badge-fail"}">${e.ok ? "OK" : "ERR"} · ${fmtNum(e.durationMs, 0)}ms</span>
      </div>`
    )
    .join("");
}

function renderWebMcpModal() {
  const wm = state.webmcp;
  if (!wm) return;
  els.webmcpModalMeta.textContent = wm.available
    ? `Active on ${wm.hostSource} (${wm.registrationMode}) · ${wm.registeredNames.length} tools registered`
    : `Standby (enable chrome://flags/#enable-webmcp-testing or call window.partupWebMcp.invokeTool) · ${wm.tools.length} tools ready`;

  els.webmcpToolsList.innerHTML = wm.tools
    .map(
      (t) => `
      <div class="webmcp-tool-card">
        <div class="webmcp-tool-head">
          <code>${escapeHtml(t.name)}</code>
          <span class="pill ${t.annotations?.readOnlyHint ? "pill-version" : "pill-muted"}">${t.annotations?.readOnlyHint ? "read-only" : "mutates UI"}</span>
        </div>
        <p>${escapeHtml(t.description)}</p>
      </div>`
    )
    .join("");

  if (els.webmcpTestTool.options.length === 0) {
    for (const t of wm.tools) {
      const opt = document.createElement("option");
      opt.value = t.name;
      opt.textContent = `${t.name} — ${t.title || ""}`;
      els.webmcpTestTool.appendChild(opt);
    }
  }
  renderWebMcpActivity();
}

const SAMPLE_ARGS = {
  list_examples: {},
  load_example: { id: "enclosure" },
  get_current_model: { includeSource: false },
  compile_partdown: {
    source: `partdown 3\npart "Agent spacer" {\n    param od = 24 mm in 12..48 mm "Outer diameter"\n    sketch s on xy { ring = circle(d: od) - circle(d: 10 mm) }\n    body = extrude(s, 8 mm)\n    check size.x <= 50 mm\n}`,
    autoFit: true,
  },
  set_parameters: { overrides: { pitch: 26 } },
  set_viewport: { view: "iso", mode: "xray", clip: { axis: "z", fraction: 0.5, flip: false } },
  capture_viewport: {},
  export_step: { download: false, includeText: true, maxChars: 2048 },
  partdown_reference: { query: "shell" },
  clear_compiler_cache: {},
};

els.webmcpTestTool.addEventListener("change", () => {
  const sample = SAMPLE_ARGS[els.webmcpTestTool.value] ?? {};
  els.webmcpTestArgs.value = JSON.stringify(sample, null, 2);
});

els.btnWebMcp.addEventListener("click", () => {
  renderWebMcpModal();
  const sample = SAMPLE_ARGS[els.webmcpTestTool.value] ?? {};
  if (!els.webmcpTestArgs.value.trim() || els.webmcpTestArgs.value.trim() === "{}") {
    els.webmcpTestArgs.value = JSON.stringify(sample, null, 2);
  }
  els.webmcpModal.classList.remove("hidden");
  els.webmcpTestTool.focus();
});

els.btnWebMcpRun.addEventListener("click", async () => {
  if (!state.webmcp) return;
  const toolName = els.webmcpTestTool.value;
  let args = {};
  try {
    const raw = els.webmcpTestArgs.value.trim();
    args = raw ? JSON.parse(raw) : {};
  } catch (err) {
    els.webmcpTestStatus.textContent = "Invalid JSON arguments";
    els.webmcpTestOutput.textContent = String(err);
    return;
  }
  els.webmcpTestStatus.textContent = "Running…";
  const t0 = performance.now();
  const result = await state.webmcp.invokeTool(toolName, args);
  const dt = performance.now() - t0;
  els.webmcpTestStatus.textContent = `${result?.isError ? "Error" : "OK"} · ${fmtNum(dt, 1)} ms`;
  const parts = (result?.content || []).map((c) =>
    c.type === "image"
      ? `[image/png base64: ${c.data.length.toLocaleString()} chars]`
      : c.text
  );
  els.webmcpTestOutput.textContent = parts.join("\n\n");
  renderWebMcpActivity();
});

function createWebMcpBridge() {
  return {
    listExamples: () =>
      EXAMPLES.map(({ id, category, title, subtitle }) => ({ id, category, title, subtitle })),

    loadExample: async (id) => {
      const ex = EXAMPLES.find((item) => item.id === id);
      if (!ex) return { ok: false, error: `Unknown example '${id}'` };
      state.hashLoadSeq++;
      state.hashDecodeWarning = null;
      state.activeExampleId = ex.id;
      state.overrides = {};
      state.paramSchemaKey = "";
      els.exampleSelect.value = ex.id;
      els.exampleTitle.textContent = ex.title;
      els.exampleSubtitle.textContent = ex.subtitle;
      els.editorInput.value = ex.source;
      updateEditorPresentation();
      clearTimeout(state.debounceTimer);
      state.debounceTimer = null;
      return compileAndWait({ autoFit: true });
    },

    getCurrentModel: (includeSource) => ({
      activeExampleId: state.activeExampleId,
      overrides: { ...state.overrides },
      source: includeSource ? els.editorInput.value : undefined,
      report: state.lastReport,
      viewport: viewport ? viewport.getState() : { available: false, error: state.webglError },
    }),

    compilePartdown: async ({ source, overrides, autoFit }) => {
      clearTimeout(state.debounceTimer);
      state.debounceTimer = null;
      state.hashLoadSeq++;
      state.hashDecodeWarning = null;
      state.activeExampleId = null;
      els.exampleSelect.value = "";
      state.overrides = overrides ? { ...overrides } : {};
      state.paramSchemaKey = "";
      els.editorInput.value = source;
      els.exampleTitle.textContent = "Custom Partdown";
      els.exampleSubtitle.textContent = "Authored via WebMCP";
      updateEditorPresentation();
      return compileAndWait({ autoFit });
    },

    setParameters: async (overrides, resetOthers) => {
      clearTimeout(state.debounceTimer);
      state.debounceTimer = null;
      const prevOverrides = { ...state.overrides };
      const next = resetOthers ? {} : { ...state.overrides };
      for (const [k, v] of Object.entries(overrides)) {
        next[k] = v;
      }
      state.overrides = next;
      const result = await compileAndWait({ autoFit: false });
      // Roll back invalid overrides so a bad agent call never poisons subsequent compiles.
      if (!result.ok) {
        state.overrides = prevOverrides;
      }
      return result;
    },

    setViewport: (opts) => {
      if (!viewport) {
        return { ok: false, error: state.webglError || "WebGL2 viewport unavailable." };
      }
      if (opts.mode) {
        viewport.setMode(opts.mode);
        document.querySelectorAll("[data-mode]").forEach((b) => {
          b.classList.toggle("active", b.dataset.mode === opts.mode);
        });
      }
      if (typeof opts.orthographic === "boolean") {
        viewport.setOrthographic(opts.orthographic);
        els.btnOrtho.classList.toggle("active", opts.orthographic);
        els.btnOrtho.setAttribute("aria-pressed", String(opts.orthographic));
        els.btnOrtho.textContent = opts.orthographic ? "Ortho" : "Persp";
      }
      if (typeof opts.showGrid === "boolean") {
        viewport.setShowGrid(opts.showGrid);
        els.btnGrid.classList.toggle("active", opts.showGrid);
        els.btnGrid.setAttribute("aria-pressed", String(opts.showGrid));
      }
      if (typeof opts.showBbox === "boolean") {
        viewport.setShowBbox(opts.showBbox);
        els.btnBbox.classList.toggle("active", opts.showBbox);
        els.btnBbox.setAttribute("aria-pressed", String(opts.showBbox));
      }
      if (typeof opts.showFrames === "boolean") {
        viewport.setShowFrames(opts.showFrames);
        els.btnFrames.classList.toggle("active", opts.showFrames);
        els.btnFrames.setAttribute("aria-pressed", String(opts.showFrames));
      }
      if (typeof opts.usePartColor === "boolean") {
        viewport.setUsePartColor(opts.usePartColor);
        els.btnColor.classList.toggle("active", opts.usePartColor);
        els.btnColor.setAttribute("aria-pressed", String(opts.usePartColor));
      }
      if (opts.clip && typeof opts.clip === "object") {
        const axisMap = { off: 0, x: 1, y: 2, z: 3 };
        if (opts.clip.axis in axisMap) state.clipAxis = axisMap[opts.clip.axis];
        if (typeof opts.clip.fraction === "number") {
          state.clipFraction = Math.max(0, Math.min(1, opts.clip.fraction));
          els.clipSlider.value = String(state.clipFraction);
        }
        if (typeof opts.clip.flip === "boolean") {
          state.clipSign = opts.clip.flip ? -1 : 1;
        }
        document.querySelectorAll("[data-clip]").forEach((b) => {
          b.classList.toggle("active", Number(b.dataset.clip) === state.clipAxis);
        });
        viewport.setClip(state.clipAxis, state.clipFraction, state.clipSign);
        updateClipReadout();
      }
      if (opts.view) {
        viewport.setViewPreset(opts.view, false);
      }
      return { ok: true, viewport: viewport.getState() };
    },

    captureViewport: () => {
      if (!viewport) {
        return { ok: false, error: state.webglError || "WebGL2 viewport unavailable." };
      }
      try {
        const shot = viewport.capturePngDataUrl();
        const prefix = "data:image/png;base64,";
        if (!shot.dataUrl || !shot.dataUrl.startsWith(prefix)) {
          return { ok: false, error: "Viewport canvas is empty or WebGL context is lost." };
        }
        return {
          ok: true,
          width: shot.width,
          height: shot.height,
          base64Png: shot.dataUrl.slice(prefix.length),
          viewport: viewport.getState(),
        };
      } catch (err) {
        return { ok: false, error: err instanceof Error ? err.message : String(err) };
      }
    },

    exportStep: async ({ download, includeText, maxChars }) => {
      try {
        const { step, elapsedMs } = await exportStepAndWait();
        if (download) {
          downloadStepText(step, state.lastStepName);
        }
        const truncated = includeText && step.length > maxChars;
        return {
          ok: true,
          schema: "AP214",
          partName: state.lastStepName,
          bytes: new Blob([step]).size,
          lines: step.split("\n").length,
          export_ms: Number(elapsedMs.toFixed(1)),
          downloaded: download,
          pmiNote: state.lastReport?.has_pmi
            ? "Semantic AP242 PMI was parsed in browser metadata; STEP file contains AP214 geometry (use native partup CLI for AP242 PMI)."
            : null,
          truncated,
          step: includeText ? (truncated ? step.slice(0, maxChars) : step) : undefined,
        };
      } catch (err) {
        return { ok: false, error: err instanceof Error ? err.message : String(err) };
      }
    },

    getSyntaxReference: (query) => {
      const q = String(query || "").trim().toLowerCase();
      if (!q) return SYNTAX_CARDS;
      return SYNTAX_CARDS.filter(
        (c) =>
          c.title.toLowerCase().includes(q) ||
          c.desc.toLowerCase().includes(q) ||
          c.snippet.toLowerCase().includes(q)
      );
    },

    clearCache: async () => clearCacheAndWait(),
  };
}

function updateWebMcpBadge(wm) {
  els.btnWebMcp.classList.toggle("webmcp-active", wm.available);
  els.btnWebMcp.classList.toggle("webmcp-standby", !wm.available);
  if (wm.available) {
    els.webmcpLabel.textContent = `WebMCP (${wm.registeredNames.length})`;
    els.btnWebMcp.title = `WebMCP active via ${wm.hostSource} (${wm.registeredNames.length} tools registered)`;
  } else {
    els.webmcpLabel.textContent = `WebMCP (${wm.tools.length})`;
    els.btnWebMcp.title = "WebMCP tools ready (click to inspect or test locally)";
  }
}

async function setupWebMcp() {
  const wm = await initWebMcp(createWebMcpBridge(), {
    onActivity: () => {
      if (!els.webmcpModal.classList.contains("hidden")) {
        renderWebMcpActivity();
      }
    },
    onStatusChange: () => {
      if (state.webmcp) {
        updateWebMcpBadge(state.webmcp);
        if (!els.webmcpModal.classList.contains("hidden")) {
          renderWebMcpModal();
        }
      }
    },
  });
  state.webmcp = wm;
  window.partupWebMcp = wm;
  updateWebMcpBadge(wm);
}

function loadSharedSource(source) {
  state.hashDecodeWarning = null;
  state.activeExampleId = null;
  els.exampleSelect.value = "";
  state.overrides = {};
  state.paramSchemaKey = "";
  state.initialSourceLoaded = true;
  const title = extractPartTitle(source) || "Shared Partdown";
  els.exampleTitle.textContent = title;
  els.exampleSubtitle.textContent = "Loaded from shared URL link";
  els.editorInput.value = source;
  updateEditorPresentation();
  clearTimeout(state.debounceTimer);
  state.debounceTimer = null;
  requestCompile({ autoFit: true });
}

async function applyHashSource({ fallbackToDefault = false } = {}) {
  const seq = ++state.hashLoadSeq;
  try {
    const decoded = await decodeCodeHash(window.location.hash);
    if (seq !== state.hashLoadSeq) return false;
    if (decoded.present) {
      loadSharedSource(decoded.source);
      return true;
    }
  } catch (err) {
    if (seq !== state.hashLoadSeq) return false;
    const msg = err instanceof Error ? err.message : String(err);
    const warning = `Could not decode #code= link (${msg}). Showing default example.`;
    state.hashDecodeWarning = warning;
    if (fallbackToDefault) {
      loadExample(EXAMPLES[0].id, { preserveHashWarning: true });
    }
    setStatus("warn", "Invalid shared link");
    els.vpErrorBanner.classList.remove("hidden");
    els.vpErrorBanner.textContent = warning;
    return false;
  }
  if (fallbackToDefault) {
    loadExample(EXAMPLES[0].id);
  }
  return false;
}

if (els.btnShareLink) {
  els.btnShareLink.addEventListener("click", async () => {
    const btn = els.btnShareLink;
    const orig = btn.textContent;
    try {
      const hash = await encodeCodeHash(els.editorInput.value);
      const url = `${window.location.origin}${window.location.pathname}${window.location.search}${hash}`;
      try {
        window.history.replaceState(null, "", url);
      } catch {
        // Ignore history restrictions (e.g. file:// origins).
      }
      if (navigator.clipboard && typeof navigator.clipboard.writeText === "function") {
        await navigator.clipboard.writeText(url);
        btn.textContent = "Link copied!";
      } else {
        btn.textContent = "Link updated";
      }
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      btn.textContent = "Share failed";
      setStatus("warn", msg);
    }
    setTimeout(() => { btn.textContent = orig; }, 1600);
  });
}

window.addEventListener("hashchange", () => {
  void applyHashSource({ fallbackToDefault: false });
});

// Boot
initExamples();
initLanguageGuide();
spawnWorker();
setupWebMcp();
if (window.location.hash && window.location.hash.includes("code=")) {
  void applyHashSource({ fallbackToDefault: true });
} else {
  state.initialSourceLoaded = true;
  loadExample(EXAMPLES[0].id);
}
