// End-to-end test of PartUp's WebMCP integration against the real compiled
// WebAssembly binary and mock W3C / Chrome ModelContext hosts.

import assert from "node:assert/strict";
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import init, { PartUpCompiler } from "./pkg/partup_wasm.js";
import { EXAMPLES, SYNTAX_CARDS } from "./examples.js";
import { detectModelContext, initWebMcp } from "./webmcp.js";

const here = path.dirname(fileURLToPath(import.meta.url));
const wasmBytes = fs.readFileSync(path.join(here, "pkg", "partup_wasm_bg.wasm"));
await init({ module_or_path: wasmBytes });

// Build a real WASM-backed bridge matching app.js's contract.
function createRealWasmBridge() {
  const compiler = new PartUpCompiler();
  let source = EXAMPLES[0].source;
  let activeExampleId = EXAMPLES[0].id;
  let overrides = {};
  let lastReport = null;
  let viewportState = {
    mode: "shaded-edges",
    orthographic: false,
    showGrid: true,
    showBbox: false,
    showFrames: true,
    usePartColor: true,
    clip: { axis: "off", fraction: 0.5, flip: false, offsetMm: null },
  };

  const compileNow = () => {
    const res = compiler.compile(source, JSON.stringify(overrides));
    const report = JSON.parse(res.report_json);
    res.free();
    lastReport = report;
    return report;
  };
  compileNow();

  return {
    compiler,
    listExamples: () =>
      EXAMPLES.map(({ id, category, title, subtitle }) => ({ id, category, title, subtitle })),
    loadExample: async (id) => {
      const ex = EXAMPLES.find((e) => e.id === id);
      activeExampleId = ex.id;
      source = ex.source;
      overrides = {};
      return compileNow();
    },
    getCurrentModel: (includeSource) => ({
      activeExampleId,
      overrides: { ...overrides },
      source: includeSource ? source : undefined,
      report: lastReport,
      viewport: viewportState,
    }),
    compilePartdown: async ({ source: nextSource, overrides: nextOverrides }) => {
      source = nextSource;
      overrides = nextOverrides ? { ...nextOverrides } : {};
      return compileNow();
    },
    setParameters: async (nextOverrides, resetOthers) => {
      overrides = resetOthers ? { ...nextOverrides } : { ...overrides, ...nextOverrides };
      return compileNow();
    },
    setViewport: (opts) => {
      if (opts.mode) viewportState.mode = opts.mode;
      if (typeof opts.orthographic === "boolean") viewportState.orthographic = opts.orthographic;
      if (opts.clip) viewportState.clip = { ...viewportState.clip, ...opts.clip };
      return { ok: true, viewport: viewportState };
    },
    captureViewport: () => ({
      ok: true,
      width: 640,
      height: 480,
      base64Png: "iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAQAAAC1HAwCAAAAC0lEQVR42mNk+A8AAQUBAScY42YAAAAASUVORK5CYII=",
      viewport: viewportState,
    }),
    exportStep: async ({ download, includeText, maxChars }) => {
      const step = compiler.export_step();
      const truncated = includeText && step.length > maxChars;
      return {
        ok: true,
        schema: "AP214",
        partName: lastReport?.name || "part",
        bytes: Buffer.byteLength(step, "utf8"),
        lines: step.split("\n").length,
        downloaded: download,
        truncated,
        step: includeText ? (truncated ? step.slice(0, maxChars) : step) : undefined,
      };
    },
    getSyntaxReference: (query) => {
      const q = String(query || "").toLowerCase();
      if (!q) return SYNTAX_CARDS;
      return SYNTAX_CARDS.filter((c) => (c.title + c.desc + c.snippet).toLowerCase().includes(q));
    },
    clearCache: async () => {
      compiler.clear_cache();
      return { ok: true };
    },
  };
}

// 1. Test W3C document.modelContext with registerTool + AbortSignal cleanup
{
  const registered = new Map();
  const mockDoc = {
    modelContext: {
      registerTool(tool, opts) {
        assert.equal(typeof tool.name, "string");
        assert.equal(typeof tool.description, "string");
        assert.equal(tool.inputSchema?.type, "object");
        assert.equal(typeof tool.execute, "function");
        assert.equal(typeof tool.annotations?.readOnlyHint, "boolean");
        assert.ok(opts?.signal instanceof AbortSignal);
        registered.set(tool.name, tool);
        opts.signal.addEventListener("abort", () => registered.delete(tool.name));
      },
    },
  };

  assert.equal(detectModelContext(mockDoc, {}).source, "document.modelContext");

  const bridge = createRealWasmBridge();
  const activities = [];
  const wm = await initWebMcp(bridge, {
    document: mockDoc,
    navigator: {},
    onActivity: (a) => activities.push(a),
  });

  assert.equal(wm.available, true);
  assert.equal(wm.hostSource, "document.modelContext");
  assert.equal(wm.registrationMode, "registerTool");
  assert.equal(registered.size, 10);
  assert.equal(wm.registrationErrors.length, 0);

  const call = async (name, args = {}) => {
    const tool = registered.get(name);
    assert.ok(tool, `expected tool ${name} to be registered`);
    return tool.execute(args);
  };

  // Exercise all 10 tools through the registered WebMCP host
  const exRes = JSON.parse((await call("list_examples")).content[0].text);
  assert.equal(exRes.examples.length, EXAMPLES.length);

  const loadRes = JSON.parse((await call("load_example", { id: "enclosure" })).content[0].text);
  assert.equal(loadRes.ok, true);
  assert.equal(loadRes.name, "Sensor housing");

  const paramRes = JSON.parse(
    (await call("set_parameters", { overrides: { width: 84, wall: 1.3 } })).content[0].text
  );
  assert.equal(paramRes.ok, true);
  assert.equal(paramRes.checks.filter((c) => !c.passed).length, 2);

  const curRes = JSON.parse((await call("get_current_model", { includeSource: false })).content[0].text);
  assert.equal(curRes.activeExampleId, "enclosure");
  assert.equal(curRes.overrides.width, 84);
  assert.equal(curRes.source, undefined);

  const compRes = JSON.parse(
    (
      await call("compile_partdown", {
        source: `partdown 3
part "WebMCP Block" {
  param w = 30 mm in 10..60 mm
  sketch s on xy { outline = rect(w, 20 mm) }
  body = extrude(s, 10 mm)
}`,
        overrides: { w: 42 },
      })
    ).content[0].text
  );
  assert.equal(compRes.ok, true);
  assert.ok(Math.abs(compRes.dimensions_mm[0] - 42) < 1e-6);

  const vpRes = JSON.parse(
    (
      await call("set_viewport", {
        view: "front",
        mode: "xray",
        orthographic: true,
        clip: { axis: "z", fraction: 0.4, flip: true },
      })
    ).content[0].text
  );
  assert.equal(vpRes.ok, true);
  assert.equal(vpRes.viewport.mode, "xray");
  assert.equal(vpRes.viewport.orthographic, true);

  const shot = await call("capture_viewport");
  assert.equal(shot.content.length, 2);
  assert.equal(shot.content[1].type, "image");
  assert.equal(shot.content[1].mimeType, "image/png");

  const stepRes = JSON.parse(
    (await call("export_step", { includeText: true, maxChars: 4096 })).content[0].text
  );
  assert.equal(stepRes.ok, true);
  assert.ok(stepRes.step.includes("ISO-10303-21;"));

  const refRes = JSON.parse((await call("partdown_reference", { query: "shell" })).content[0].text);
  assert.ok(refRes.cards.length >= 1);

  const cacheRes = JSON.parse((await call("clear_compiler_cache")).content[0].text);
  assert.equal(cacheRes.ok, true);

  // Input validation & error handling checks
  const badEx = await call("load_example", { id: "nonexistent" });
  assert.equal(badEx.isError, true);

  const badOverrides = await call("set_parameters", { overrides: { width: Number.NaN } });
  assert.equal(badOverrides.isError, true);

  const badCompileOv = await call("compile_partdown", { source: "partdown 2\npart \"A\" {}", overrides: [1, 2] });
  assert.equal(badCompileOv.isError, true);

  const badVpMode = await call("set_viewport", { mode: "wireframe_invalid" });
  assert.equal(badVpMode.isError, true);

  const badClipFrac = await call("set_viewport", { clip: { axis: "z", fraction: Number.NaN } });
  assert.equal(badClipFrac.isError, true);

  const badMaxChars = await call("export_step", { maxChars: -10 });
  assert.equal(badMaxChars.isError, true);

  assert.equal(activities.length, 16);

  // AbortSignal unregistration on dispose
  wm.dispose();
  assert.equal(registered.size, 0);
  bridge.compiler.free();
  console.log("OK document.modelContext registerTool + 10 tools + validation + AbortSignal dispose");
}

// 1b. Non-TypeError registration failure is surfaced rather than silently retried
{
  let calls = 0;
  const mockDoc = {
    modelContext: {
      registerTool(tool, _opts) {
        calls++;
        throw new Error(`duplicate tool ${tool.name}`);
      },
    },
  };
  const bridge = createRealWasmBridge();
  const wm = await initWebMcp(bridge, { document: mockDoc, navigator: {} });
  assert.equal(calls, 10, "non-TypeError errors should not double-call registerTool");
  assert.equal(wm.registrationErrors.length, 10);
  assert.equal(wm.available, false);
  wm.dispose();
  bridge.compiler.free();
  console.log("OK non-TypeError registerTool errors surfaced without blind retry");
}

// 2. Test navigator.modelContext fallback with provideContext + clearContext
{
  let provided = [];
  let cleared = false;
  const mockNav = {
    modelContext: {
      provideContext({ tools }) {
        provided = tools;
      },
      clearContext() {
        cleared = true;
        provided = [];
      },
    },
  };
  assert.equal(detectModelContext({}, mockNav).source, "navigator.modelContext");
  const bridge = createRealWasmBridge();
  const wm = await initWebMcp(bridge, { document: {}, navigator: mockNav });
  assert.equal(wm.available, true);
  assert.equal(wm.hostSource, "navigator.modelContext");
  assert.equal(wm.registrationMode, "provideContext");
  assert.equal(provided.length, 10);
  wm.dispose();
  assert.equal(cleared, true);
  bridge.compiler.free();
  console.log("OK navigator.modelContext provideContext + clearContext fallback");
}

// 3. Test standby mode when no WebMCP host is present + late reconnect
{
  const mockDoc = {};
  let statusChanges = 0;
  const bridge = createRealWasmBridge();
  const wm = await initWebMcp(bridge, {
    document: mockDoc,
    navigator: {},
    onStatusChange: () => {
      statusChanges++;
    },
  });
  assert.equal(wm.available, false);
  assert.equal(wm.registrationMode, "standby");
  const res = JSON.parse((await wm.invokeTool("list_examples")).content[0].text);
  assert.equal(res.examples.length, EXAMPLES.length);

  // Simulate late-injected document.modelContext (extension or Origin Trial)
  const lateRegistered = [];
  mockDoc.modelContext = {
    registerTool(tool) {
      lateRegistered.push(tool.name);
    },
  };
  const connected = await wm.reconnect();
  assert.equal(connected, true);
  assert.equal(wm.available, true);
  assert.equal(wm.hostSource, "document.modelContext");
  assert.equal(wm.registrationMode, "registerTool");
  assert.equal(lateRegistered.length, 10);
  assert.equal(statusChanges, 1);

  wm.dispose();
  bridge.compiler.free();
  console.log("OK standby mode + local invokeTool + late reconnect");
}

console.log("\nAll PartUp WebMCP tests passed.");
