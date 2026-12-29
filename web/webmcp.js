// WebMCP (Web Model Context Protocol) integration for the PartUp browser demo.
//
// Feature-detects the W3C WebML Community Group entry point
// (`document.modelContext`) with automatic fallback to Chrome's early preview
// (`navigator.modelContext`). Registers typed CAD authoring, inspection,
// viewport, and STEP export tools so browser-embedded AI agents can drive the
// PartUp WebAssembly compiler directly inside the active user session.

const VALID_VIEWS = new Set([
  "iso", "iso-back", "front", "back", "right", "left", "top", "bottom", "fit",
]);
const VALID_MODES = new Set(["shaded-edges", "shaded", "xray", "line-art"]);
const VALID_CLIP_AXES = new Set(["off", "x", "y", "z"]);

function textResult(payload, isError = false) {
  const text = typeof payload === "string" ? payload : JSON.stringify(payload, null, 2);
  const res = {
    content: [{ type: "text", text }],
  };
  if (isError) res.isError = true;
  return res;
}

function validateOverridesObject(overrides, fieldName = "overrides") {
  if (typeof overrides !== "object" || overrides === null || Array.isArray(overrides)) {
    return { error: `\`${fieldName}\` must be a JSON object mapping parameter names to finite numbers.` };
  }
  const clean = {};
  for (const [k, v] of Object.entries(overrides)) {
    if (typeof v !== "number" || !Number.isFinite(v)) {
      return { error: `Parameter override '${k}' must be a finite number.` };
    }
    clean[k] = v;
  }
  return { overrides: clean };
}

/**
 * Resolve the active WebMCP ModelContext host, if provided by the browser or a
 * polyfill. Prefers `document.modelContext` (current W3C draft) and falls back
 * to `navigator.modelContext` (early Chrome preview).
 */
export function detectModelContext(doc = globalThis.document, nav = globalThis.navigator) {
  if (doc && typeof doc.modelContext === "object" && doc.modelContext !== null) {
    return { host: doc.modelContext, source: "document.modelContext" };
  }
  if (nav && typeof nav.modelContext === "object" && nav.modelContext !== null) {
    return { host: nav.modelContext, source: "navigator.modelContext" };
  }
  return { host: null, source: null };
}

/**
 * Build the PartUp WebMCP tool definitions bound to application callbacks.
 */
export function buildPartUpTools(bridge) {
  const exampleIds = bridge.listExamples().map((e) => e.id);

  return [
    {
      name: "list_examples",
      title: "List Partdown examples",
      description:
        "List all bundled Partdown 2 and Partdown 3 demonstration parts with their IDs, titles, categories, and summaries.",
      inputSchema: {
        type: "object",
        properties: {},
        additionalProperties: false,
      },
      annotations: {
        readOnlyHint: true,
      },
      execute: async () => textResult({ examples: bridge.listExamples() }),
    },
    {
      name: "load_example",
      title: "Load a bundled Partdown example",
      description:
        "Load one of the bundled Partdown examples into the editor, reset parameter overrides, compile the B-rep solid, fit the 3D camera, and return geometry metrics.",
      inputSchema: {
        type: "object",
        properties: {
          id: {
            type: "string",
            enum: exampleIds,
            description: "Example identifier returned by list_examples (for example 'jig', 'flange', 'bearing', 'enclosure', 'nozzle', or 'spring').",
          },
        },
        required: ["id"],
        additionalProperties: false,
      },
      annotations: {
        readOnlyHint: false,
      },
      execute: async (args = {}) => {
        if (!args.id || !exampleIds.includes(args.id)) {
          return textResult(
            { ok: false, error: `Unknown example '${args.id}'. Valid IDs: ${exampleIds.join(", ")}` },
            true
          );
        }
        const out = await bridge.loadExample(args.id);
        return textResult(out, !out.ok);
      },
    },
    {
      name: "get_current_model",
      title: "Inspect current Partdown model",
      description:
        "Read the current Partdown source code, active parameter overrides, compilation report (dimensions, volume, mass, topology, checks, PMI, frames, warnings, and errors), and current 3D viewport settings.",
      inputSchema: {
        type: "object",
        properties: {
          includeSource: {
            type: "boolean",
            description: "Include the full Partdown source text (default: true).",
          },
        },
        additionalProperties: false,
      },
      annotations: {
        readOnlyHint: true,
      },
      execute: async (args = {}) => {
        const includeSource = args.includeSource !== false;
        return textResult(bridge.getCurrentModel(includeSource));
      },
    },
    {
      name: "compile_partdown",
      title: "Compile Partdown source",
      description:
        "Write Partdown 2 or Partdown 3 source code into the editor, compile it to a 3D B-rep solid via PartUp WebAssembly, update the 3D viewport and inspector, and return measurements, checks, or located diagnostics (including nearest edge/face witnesses on selector misses).",
      inputSchema: {
        type: "object",
        properties: {
          source: {
            type: "string",
            description: "Complete Partdown 2 or Partdown 3 part document starting with `partdown 2` or `partdown 3`.",
          },
          overrides: {
            type: "object",
            description: "Optional numeric parameter overrides keyed by parameter name (millimetres for lengths, degrees for angles).",
            additionalProperties: { type: "number" },
          },
          autoFit: {
            type: "boolean",
            description: "Refit the 3D camera to the compiled solid (default: true).",
          },
        },
        required: ["source"],
        additionalProperties: false,
      },
      annotations: {
        readOnlyHint: false,
      },
      execute: async (args = {}) => {
        if (typeof args.source !== "string" || !args.source.trim()) {
          return textResult({ ok: false, error: "`source` must be a non-empty Partdown string." }, true);
        }
        let cleanOverrides = undefined;
        if (args.overrides !== undefined) {
          const check = validateOverridesObject(args.overrides, "overrides");
          if (check.error) {
            return textResult({ ok: false, error: check.error }, true);
          }
          cleanOverrides = check.overrides;
        }
        const out = await bridge.compilePartdown({
          source: args.source,
          overrides: cleanOverrides,
          autoFit: args.autoFit !== false,
        });
        return textResult(out, !out.ok);
      },
    },
    {
      name: "set_parameters",
      title: "Update parametric overrides",
      description:
        "Override one or more declared `param` values on the active Partdown model, update the live UI sliders, recompile using PartUp's incremental B-rep prefix cache, and return the updated measurements and design checks.",
      inputSchema: {
        type: "object",
        properties: {
          overrides: {
            type: "object",
            description: "Map of parameter names to finite numeric values (mm for length, deg for angle).",
            additionalProperties: { type: "number" },
          },
          resetOthers: {
            type: "boolean",
            description: "When true, clear any previous parameter overrides not listed in `overrides` (default: false).",
          },
        },
        required: ["overrides"],
        additionalProperties: false,
      },
      annotations: {
        readOnlyHint: false,
      },
      execute: async (args = {}) => {
        const check = validateOverridesObject(args.overrides, "overrides");
        if (check.error) {
          return textResult({ ok: false, error: check.error }, true);
        }
        const out = await bridge.setParameters(check.overrides, Boolean(args.resetOthers));
        return textResult(out, !out.ok);
      },
    },
    {
      name: "set_viewport",
      title: "Configure 3D CAD viewport",
      description:
        "Control the interactive WebGL2 3D viewport camera preset, shading mode, projection, overlays (grid, bounding box, frames, part color), and X/Y/Z half-space section clip plane.",
      inputSchema: {
        type: "object",
        properties: {
          view: {
            type: "string",
            enum: [...VALID_VIEWS],
            description: "Camera preset to snap to.",
          },
          mode: {
            type: "string",
            enum: [...VALID_MODES],
            description: "Surface and edge display mode.",
          },
          orthographic: {
            type: "boolean",
            description: "Use orthographic projection when true, perspective when false.",
          },
          showGrid: { type: "boolean", description: "Show millimeter ground grid." },
          showBbox: { type: "boolean", description: "Show 3D bounding box wireframe." },
          showFrames: { type: "boolean", description: "Show named coordinate frame triads." },
          usePartColor: { type: "boolean", description: "Tint solid with declared Partdown color." },
          clip: {
            type: "object",
            description: "Live half-space section cut plane.",
            properties: {
              axis: {
                type: "string",
                enum: [...VALID_CLIP_AXES],
                description: "Section cut axis or 'off' to disable.",
              },
              fraction: {
                type: "number",
                minimum: 0,
                maximum: 1,
                description: "Normalized position along the solid's extent (0..1).",
              },
              flip: {
                type: "boolean",
                description: "Invert which half-space is kept.",
              },
            },
            additionalProperties: false,
          },
        },
        additionalProperties: false,
      },
      annotations: {
        readOnlyHint: false,
      },
      execute: async (args = {}) => {
        if (args.view !== undefined && !VALID_VIEWS.has(args.view)) {
          return textResult(
            { ok: false, error: `Invalid view '${args.view}'. Expected one of: ${[...VALID_VIEWS].join(", ")}` },
            true
          );
        }
        if (args.mode !== undefined && !VALID_MODES.has(args.mode)) {
          return textResult(
            { ok: false, error: `Invalid mode '${args.mode}'. Expected one of: ${[...VALID_MODES].join(", ")}` },
            true
          );
        }
        if (args.clip !== undefined) {
          if (typeof args.clip !== "object" || args.clip === null || Array.isArray(args.clip)) {
            return textResult({ ok: false, error: "`clip` must be an object." }, true);
          }
          if (args.clip.axis !== undefined && !VALID_CLIP_AXES.has(args.clip.axis)) {
            return textResult(
              { ok: false, error: `Invalid clip.axis '${args.clip.axis}'. Expected off, x, y, or z.` },
              true
            );
          }
          if (
            args.clip.fraction !== undefined &&
            (typeof args.clip.fraction !== "number" ||
              !Number.isFinite(args.clip.fraction) ||
              args.clip.fraction < 0 ||
              args.clip.fraction > 1)
          ) {
            return textResult({ ok: false, error: "`clip.fraction` must be a finite number in 0..1." }, true);
          }
        }
        const out = bridge.setViewport(args);
        return textResult(out, !out.ok);
      },
    },
    {
      name: "capture_viewport",
      title: "Capture 3D viewport PNG",
      description:
        "Render the current WebGL2 3D viewport and return a PNG screenshot (base64 image content block) along with active camera, display mode, and dimensions for visual inspection.",
      inputSchema: {
        type: "object",
        properties: {},
        additionalProperties: false,
      },
      annotations: {
        readOnlyHint: true,
      },
      execute: async () => {
        const shot = bridge.captureViewport();
        if (!shot.ok) {
          return textResult(shot, true);
        }
        const content = [
          {
            type: "text",
            text: JSON.stringify(
              {
                ok: true,
                width: shot.width,
                height: shot.height,
                viewport: shot.viewport,
              },
              null,
              2
            ),
          },
        ];
        if (shot.base64Png) {
          content.push({
            type: "image",
            mimeType: "image/png",
            data: shot.base64Png,
          });
        }
        return { content };
      },
    },
    {
      name: "export_step",
      title: "Export ISO 10303-21 STEP solid",
      description:
        "Export the currently compiled B-rep solid from WebAssembly as ISO 10303-21 AP214 STEP text, with optional browser file download and configurable text truncation limit.",
      inputSchema: {
        type: "object",
        properties: {
          download: {
            type: "boolean",
            description: "Trigger a browser `.step` file download in addition to returning STEP details (default: false).",
          },
          includeText: {
            type: "boolean",
            description: "Include the raw STEP file text in the response (default: true).",
          },
          maxChars: {
            type: "integer",
            minimum: 256,
            maximum: 2000000,
            description: "Optional character cap when `includeText` is true (default: 64000).",
          },
        },
        additionalProperties: false,
      },
      annotations: {
        readOnlyHint: false,
      },
      execute: async (args = {}) => {
        let maxChars = 64000;
        if (args.maxChars !== undefined) {
          if (typeof args.maxChars !== "number" || !Number.isFinite(args.maxChars) || args.maxChars < 256) {
            return textResult(
              { ok: false, error: "`maxChars` must be a finite integer between 256 and 2000000." },
              true
            );
          }
          maxChars = Math.min(2000000, Math.floor(args.maxChars));
        }
        const out = await bridge.exportStep({
          download: Boolean(args.download),
          includeText: args.includeText !== false,
          maxChars,
        });
        return textResult(out, !out.ok);
      },
    },
    {
      name: "partdown_reference",
      title: "Partdown 2 & 3 syntax reference",
      description:
        "Look up canonical Partdown 2 and Partdown 3 syntax cards (parameters, 2D sketches & Booleans, arcs/splines, 3D operations, holes/shells/finishes, and AP242 PMI) before authoring Partdown code.",
      inputSchema: {
        type: "object",
        properties: {
          query: {
            type: "string",
            description: "Optional keyword filter (e.g. 'arc', 'shell', 'loft', 'pmi', 'param'). Omit to return all syntax cards.",
          },
        },
        additionalProperties: false,
      },
      annotations: {
        readOnlyHint: true,
      },
      execute: async (args = {}) => {
        const cards = bridge.getSyntaxReference(args.query || "");
        return textResult({
          partdownVersions: [2, 3],
          keyRules: [
            "Use // for comments (not #).",
            "Use & for 2D sketch intersection (not *).",
            "3-point arcs use `through:` (not `via:`); `radius:` and `center:` arcs require `way: cw|ccw`.",
            "Omit `depth:` on `cut(...)` or `hole(...)` for through features; use positive heights with `down: true` or `both: true`.",
            "Dimensionless integer parameters require explicit `: count` in both Partdown 2 and Partdown 3.",
          ],
          cards,
        });
      },
    },
    {
      name: "clear_compiler_cache",
      title: "Clear incremental B-rep cache",
      description: "Clear PartUp's in-memory incremental B-rep prefix cache so the next compile builds all features from scratch.",
      inputSchema: {
        type: "object",
        properties: {},
        additionalProperties: false,
      },
      annotations: {
        readOnlyHint: false,
      },
      execute: async () => textResult(await bridge.clearCache()),
    },
  ];
}

/**
 * Register PartUp tools with the browser's WebMCP host (if available) and
 * return a controller object for lifecycle teardown, diagnostics, and local
 * inspection/testing.
 */
export async function initWebMcp(bridge, options = {}) {
  const doc = options.document ?? globalThis.document;
  const nav = options.navigator ?? globalThis.navigator;
  const onActivity = typeof options.onActivity === "function" ? options.onActivity : null;
  const onStatusChange =
    typeof options.onStatusChange === "function" ? options.onStatusChange : null;

  const rawTools = buildPartUpTools(bridge);
  const log = [];

  const wrappedTools = rawTools.map((tool) => ({
    ...tool,
    execute: async (args = {}, client) => {
      const startedAt = Date.now();
      const t0 = typeof performance !== "undefined" ? performance.now() : startedAt;
      try {
        const result = await tool.execute(args ?? {}, client);
        const durationMs =
          (typeof performance !== "undefined" ? performance.now() : Date.now()) - t0;
        const entry = {
          tool: tool.name,
          args: args ?? {},
          ok: !result?.isError,
          durationMs,
          timestamp: new Date(startedAt).toISOString(),
        };
        log.unshift(entry);
        if (log.length > 30) log.pop();
        if (onActivity) onActivity(entry);
        return result;
      } catch (err) {
        const durationMs =
          (typeof performance !== "undefined" ? performance.now() : Date.now()) - t0;
        const message = err instanceof Error ? err.message : String(err);
        const entry = {
          tool: tool.name,
          args: args ?? {},
          ok: false,
          error: message,
          durationMs,
          timestamp: new Date(startedAt).toISOString(),
        };
        log.unshift(entry);
        if (log.length > 30) log.pop();
        if (onActivity) onActivity(entry);
        return textResult({ ok: false, error: message }, true);
      }
    },
  }));

  const toolMap = new Map(wrappedTools.map((t) => [t.name, t]));
  let { host, source } = detectModelContext(doc, nav);
  let controller = new AbortController();
  let mode = "standby";
  const registeredNames = [];
  const registrationErrors = [];

  const registerAll = async () => {
    registeredNames.length = 0;
    registrationErrors.length = 0;
    if (!host) return;
    controller = new AbortController();

    if (typeof host.registerTool === "function") {
      mode = "registerTool";
      const prefersOneArg = host.registerTool.length === 1;
      for (const tool of wrappedTools) {
        try {
          if (prefersOneArg) {
            await host.registerTool(tool);
          } else {
            await host.registerTool(tool, { signal: controller.signal });
          }
          registeredNames.push(tool.name);
        } catch (err) {
          // Only fall back to 1-arg registration on arity/options TypeError so
          // real schema or duplicate-name errors are surfaced faithfully.
          if (!prefersOneArg && err instanceof TypeError) {
            try {
              await host.registerTool(tool);
              registeredNames.push(tool.name);
              continue;
            } catch (innerErr) {
              registrationErrors.push({
                tool: tool.name,
                error: innerErr instanceof Error ? innerErr.message : String(innerErr),
              });
              continue;
            }
          }
          registrationErrors.push({
            tool: tool.name,
            error: err instanceof Error ? err.message : String(err),
          });
        }
      }
    } else if (typeof host.provideContext === "function") {
      mode = "provideContext";
      try {
        await host.provideContext({ tools: wrappedTools });
        for (const t of wrappedTools) registeredNames.push(t.name);
      } catch (err) {
        registrationErrors.push({
          tool: "*",
          error: err instanceof Error ? err.message : String(err),
        });
      }
    }
  };

  const unregisterAll = () => {
    controller.abort();
    if (host && typeof host.unregisterTool === "function") {
      for (const name of registeredNames) {
        try {
          host.unregisterTool(name);
        } catch {
          // Ignore already-unregistered tools (e.g. via AbortSignal).
        }
      }
    } else if (host && mode === "provideContext" && typeof host.clearContext === "function") {
      try {
        host.clearContext();
      } catch {
        // Ignore cleanup errors on unload.
      }
    }
    registeredNames.length = 0;
  };

  await registerAll();

  const reconnect = async () => {
    if (host && registeredNames.length > 0) return true;
    const detected = detectModelContext(doc, nav);
    if (!detected.host) return false;
    host = detected.host;
    source = detected.source;
    await registerAll();
    const ok = Boolean(host && registeredNames.length > 0);
    if (ok && onStatusChange) onStatusChange();
    return ok;
  };

  const onLoad = () => {
    if (!host || registeredNames.length === 0) {
      reconnect();
    }
  };
  const onPageHide = () => unregisterAll();
  const onPageShow = (event) => {
    if (event?.persisted && registeredNames.length === 0) {
      reconnect();
    }
  };

  if (typeof globalThis.addEventListener === "function") {
    globalThis.addEventListener("load", onLoad, { once: true });
    globalThis.addEventListener("pagehide", onPageHide);
    globalThis.addEventListener("pageshow", onPageShow);
  }

  const dispose = () => {
    unregisterAll();
    if (typeof globalThis.removeEventListener === "function") {
      globalThis.removeEventListener("load", onLoad);
      globalThis.removeEventListener("pagehide", onPageHide);
      globalThis.removeEventListener("pageshow", onPageShow);
    }
  };

  return {
    get available() {
      return Boolean(host && registeredNames.length > 0);
    },
    get hostSource() {
      return source;
    },
    get registrationMode() {
      return mode;
    },
    tools: wrappedTools.map(({ execute: _exec, ...meta }) => meta),
    registeredNames,
    registrationErrors,
    getLog: () => [...log],
    reconnect,
    invokeTool: async (name, args = {}) => {
      const tool = toolMap.get(name);
      if (!tool) {
        return textResult({ ok: false, error: `Unknown WebMCP tool '${name}'` }, true);
      }
      return tool.execute(args);
    },
    dispose,
  };
}
