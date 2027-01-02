// Unit tests for PartUp playground `#code=...` URL hash deep-link codec,
// including raw-deflate interoperability with Python's `zlib.compressobj(wbits=-15)`
// and safety guards against corrupt or oversized payloads.

import assert from "node:assert/strict";
import zlib from "node:zlib";
import {
  MAX_CODE_BYTES,
  MAX_ENCODED_CHARS,
  bytesToBase64Url,
  decodeCodeHash,
  encodeCodeHash,
  extractCodeParam,
  extractPartTitle,
} from "./share.js";

const SAMPLE = `partdown 3
part "Flanged Spacer" {
  // UTF-8 check: Ø12 mm ±0.05
  param od = 24 mm in 12..48 mm
  sketch s on xy { ring = circle(d: od) - circle(d: 10 mm) }
  body = extrude(s, 8 mm)
}`;

// 1. No hash / unrelated hash
{
  assert.deepEqual(await decodeCodeHash(""), { present: false, source: null, encoding: null });
  assert.deepEqual(await decodeCodeHash("#section=1"), { present: false, source: null, encoding: null });
  assert.equal(extractCodeParam("#a=1&code=z:abc&b=2"), "z:abc");
}

// 2. Round-trip deflate-raw (`#code=z:...`)
{
  const hash = await encodeCodeHash(SAMPLE);
  assert.ok(hash.startsWith("#code=z:"), `expected #code=z:, got ${hash.slice(0, 12)}`);
  const payload = hash.slice("#code=z:".length);
  assert.ok(!payload.includes("="), "base64url payload should omit padding");
  assert.ok(!payload.includes("+") && !payload.includes("/"), "base64url payload must be URL-safe");

  const decoded = await decodeCodeHash(hash);
  assert.equal(decoded.present, true);
  assert.equal(decoded.encoding, "z");
  assert.equal(decoded.source, SAMPLE);
  assert.equal(extractPartTitle(decoded.source), "Flanged Spacer");
}

// 3. Interoperability with raw deflate produced externally (matches Python zlib wbits=-15)
{
  const rawDeflated = zlib.deflateRawSync(Buffer.from(SAMPLE, "utf8"), { level: 9 });
  const hash = `#code=z:${bytesToBase64Url(new Uint8Array(rawDeflated))}`;
  const decoded = await decodeCodeHash(hash);
  assert.equal(decoded.present, true);
  assert.equal(decoded.encoding, "z");
  assert.equal(decoded.source, SAMPLE);
}

// 4. Plain base64url (`#code=b:...`) and unprefixed fallback (`#code=...`)
{
  const hashB = await encodeCodeHash(SAMPLE, { preferDeflate: false });
  assert.ok(hashB.startsWith("#code=b:"));
  const decB = await decodeCodeHash(hashB);
  assert.equal(decB.source, SAMPLE);
  assert.equal(decB.encoding, "b");

  const unprefixed = `#code=${hashB.slice("#code=b:".length)}`;
  const decUnprefixed = await decodeCodeHash(unprefixed);
  assert.equal(decUnprefixed.source, SAMPLE);
  assert.equal(decUnprefixed.encoding, "b");

  // URL-encoded colon (%3A) tolerance
  const urlEncoded = hashB.replace("b:", "b%3A");
  const decEncoded = await decodeCodeHash(urlEncoded);
  assert.equal(decEncoded.source, SAMPLE);
}

// 5. Corrupt, oversized, & unknown-prefix payloads reject cleanly
{
  await assert.rejects(() => decodeCodeHash("#code="), /empty/i);
  await assert.rejects(() => decodeCodeHash("#code=x:AAAA"), /unsupported/i);
  await assert.rejects(
    () => decodeCodeHash(`#code=${"p".repeat(128)}:AAAA`),
    (err) => err instanceof Error && err.message.includes(`'${"p".repeat(16)}:'`)
  );
  await assert.rejects(
    () => decodeCodeHash(`#code=${"A".repeat(MAX_ENCODED_CHARS + 32)}`),
    /character limit/i
  );
  await assert.rejects(() => decodeCodeHash("#code=b:not!valid!base64"), /invalid/i);
  await assert.rejects(() => decodeCodeHash("#code=z:AAAAAAAA"));
}

// 6. Deflate-bomb protection: a tiny compressed stream expanding past MAX_CODE_BYTES must reject
{
  const bombBytes = Buffer.alloc(MAX_CODE_BYTES + 4096, 0x41); // 260 KiB of 'A' compresses to < 300 bytes
  const deflatedBomb = zlib.deflateRawSync(bombBytes, { level: 9 });
  assert.ok(deflatedBomb.length < 1024, "sanity check: bomb payload is tiny when compressed");
  const hash = `#code=z:${bytesToBase64Url(new Uint8Array(deflatedBomb))}`;
  await assert.rejects(() => decodeCodeHash(hash), /safety limit/i);

  // Also test custom tighter limit
  const bigPlain = "a".repeat(2048);
  const hashPlain = await encodeCodeHash(bigPlain, { preferDeflate: false });
  await assert.rejects(() => decodeCodeHash(hashPlain, { maxBytes: 1024 }), /safety limit/i);
}

console.log("All PartUp playground #code= deep-link tests passed.");
