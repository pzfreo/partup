// End-to-end verification of the compiled PartUp WebAssembly bundle against
// every bundled browser example, parameter overrides, incremental cache reuse,
// structured diagnostics, and ISO 10303-21 STEP export.

import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import init, { PartUpCompiler, partup_version } from "./pkg/partup_wasm.js";
import { EXAMPLES } from "./examples.js";

const here = path.dirname(fileURLToPath(import.meta.url));
const wasmBytes = fs.readFileSync(path.join(here, "pkg", "partup_wasm_bg.wasm"));
await init({ module_or_path: wasmBytes });

console.log(`PartUp WASM v${partup_version()} (${(wasmBytes.length / (1024 * 1024)).toFixed(2)} MB)`);

const compiler = new PartUpCompiler();
let failures = 0;

for (const ex of EXAMPLES) {
  const t0 = performance.now();
  const res = compiler.compile(ex.source, "{}");
  const dt = (performance.now() - t0).toFixed(1);
  const report = JSON.parse(res.take_report_json());
  const posLen = res.take_positions().length;
  const normLen = res.take_normals().length;
  const idxLen = res.take_indices().length;
  const edgeLen = res.take_edges().length;
  res.free();

  if (!report.ok) {
    console.error(`FAIL ${ex.id}:`, JSON.stringify(report.errors));
    failures++;
    continue;
  }
  const step = compiler.export_step();
  const hasIso = step.includes("ISO-10303-21;") && step.includes("END-ISO-10303-21;");
  const validMesh = posLen > 0 && posLen === normLen && idxLen > 0 && edgeLen > 0;
  if (!hasIso || !validMesh) {
    console.error(`INVALID ${ex.id}:`, { hasIso, posLen, normLen, idxLen, edgeLen });
    failures++;
    continue;
  }
  console.log(
    `OK ${ex.id.padEnd(10)} | ${dt.padStart(6)}ms | ${String(idxLen / 3).padStart(6)} tris | ` +
    `${String(edgeLen / 6).padStart(5)} edges | ${(step.length / 1024).toFixed(1).padStart(6)}KB STEP | ` +
    `params=${report.parameters.length} checks=${report.checks.length} pmi=${report.has_pmi}`
  );
}

// Parameter override & live check reactivity on Partdown 3 enclosure
{
  const enc = EXAMPLES.find((e) => e.id === "enclosure");
  const r = compiler.compile(enc.source, JSON.stringify({ width: 84, wall: 1.3 }));
  const rep = JSON.parse(r.report_json);
  r.free();
  const failed = (rep.checks || []).filter((c) => !c.passed).map((c) => c.name);
  if (!rep.ok || failed.length !== 2) {
    console.error("FAIL enclosure live check reactivity:", rep.checks);
    failures++;
  } else {
    console.log("OK enclosure override triggers expected failing checks:", failed.join(", "));
  }
}

// Parameter overrides, frame_sets & exact dimension check on drilling jig
{
  const jig = EXAMPLES.find((e) => e.id === "jig");
  const r = compiler.compile(jig.source, JSON.stringify({ pitch: 26, depth: 12, holed: 6 }));
  const rep = JSON.parse(r.take_report_json());
  r.free();
  if (
    !rep.ok ||
    Math.abs(rep.dimensions_mm[0] - 40.0) > 1e-5 ||
    Math.abs(rep.dimensions_mm[2] - 12.0) > 1e-5 ||
    !Array.isArray(rep.frames) ||
    rep.frames.length !== 2
  ) {
    console.error("FAIL jig override or frame_sets:", rep.dimensions_mm, rep.frames);
    failures++;
  } else {
    console.log(
      "OK jig override dims:",
      rep.dimensions_mm.map((x) => Number(x.toFixed(2))),
      "frames:",
      rep.frames.map((f) => f.name)
    );
  }
}

// Incremental cache prefix reuse check: editing trailing feature reuses prior steps
{
  const base = `partdown 2
part "CacheDemo" {
  sketch s on xy { r = rect(40, 20) }
  plate = extrude(s, 8)
  b1 = hole(plate.top, at: [-10, 0], d: 4)
  b2 = hole(plate.top, at: [10, 0], d: 4)
}`;
  const edited = base.replace("d: 4)\n}", "d: 6)\n}");
  compiler.clear_cache();
  const r1 = compiler.compile(base, "{}");
  r1.free();
  const r2 = compiler.compile(edited, "{}");
  const rep2 = JSON.parse(r2.report_json);
  r2.free();
  if (!rep2.ok || !(rep2.cache && rep2.cache.reused_steps >= 2)) {
    console.error("FAIL incremental cache reuse:", rep2.cache);
    failures++;
  } else {
    console.log(
      `OK incremental cache reused ${rep2.cache.reused_steps}/${rep2.cache.total_steps} steps`
    );
  }
}

// Structured syntax error location reporting
{
  const r = compiler.compile('partdown 2\npart "Bad" {\n  broken_stmt\n}', "{}");
  const rep = JSON.parse(r.report_json);
  r.free();
  if (rep.ok || !Array.isArray(rep.errors) || rep.errors.length === 0 || !rep.errors[0].line) {
    console.error("FAIL structured error diagnostic:", rep);
    failures++;
  } else {
    console.log(`OK located syntax error at line ${rep.errors[0].line}:${rep.errors[0].column}`);
  }
}

compiler.free();
if (failures > 0) {
  console.error(`\n${failures} check(s) failed.`);
  process.exit(1);
}
console.log("\nAll PartUp browser WASM end-to-end checks passed.");
