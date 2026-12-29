// Web Worker hosting the PartUp WebAssembly compiler and incremental cache.
// Running B-rep compilation off the main thread keeps the 3D WebGL2 viewport
// responsive at 60 FPS during live editing and slider drags.

import init, { PartUpCompiler, partup_version } from "./pkg/partup_wasm.js";

let compiler = null;

async function ensureReady() {
  if (!compiler) {
    await init();
    compiler = new PartUpCompiler();
  }
  return compiler;
}

self.onmessage = async (event) => {
  const msg = event.data;
  if (!msg || typeof msg.type !== "string") return;

  try {
    if (msg.type === "init") {
      await ensureReady();
      self.postMessage({
        type: "ready",
        version: partup_version(),
      });
      return;
    }

    if (msg.type === "clear_cache") {
      const c = await ensureReady();
      c.clear_cache();
      self.postMessage({ type: "cache_cleared", id: msg.id });
      return;
    }

    if (msg.type === "compile") {
      const c = await ensureReady();
      const t0 = performance.now();
      const res = c.compile(msg.source ?? "", msg.overridesJson ?? "{}");
      const elapsedMs = performance.now() - t0;

      let report, positions, normals, indices, edges;
      try {
        report = JSON.parse(res.take_report_json());
        positions = res.take_positions();
        normals = res.take_normals();
        indices = res.take_indices();
        edges = res.take_edges();
      } finally {
        res.free();
      }

      self.postMessage(
        {
          type: "compiled",
          id: msg.id,
          elapsedMs,
          report,
          positions,
          normals,
          indices,
          edges,
        },
        [positions.buffer, normals.buffer, indices.buffer, edges.buffer]
      );
      return;
    }

    if (msg.type === "export_step") {
      const c = await ensureReady();
      const t0 = performance.now();
      const step = c.export_step();
      const elapsedMs = performance.now() - t0;
      self.postMessage({
        type: "step",
        id: msg.id,
        action: msg.action || "download",
        elapsedMs,
        step,
      });
      return;
    }
  } catch (err) {
    const trapped =
      err instanceof WebAssembly.RuntimeError ||
      /unreachable|memory access out of bounds/i.test(String(err));
    if (trapped) {
      compiler = null;
    }
    self.postMessage({
      type: "error",
      id: msg.id,
      requestType: msg.type,
      trapped,
      message: err instanceof Error ? err.message : String(err),
    });
  }
};
