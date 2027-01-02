// Compact, zero-dependency URL hash encoding/decoding for 1-click PartUp
// browser playground deep-links:
//   #code=z:<base64url(deflate-raw(utf8))>
//   #code=b:<base64url(utf8)>
//   #code=<base64url(utf8)>  (unprefixed fallback)

export const MAX_CODE_BYTES = 256 * 1024;
export const MAX_ENCODED_CHARS = 384 * 1024;

const BASE64URL_RE = /^[A-Za-z0-9_-]*={0,2}$/;

export function bytesToBase64Url(bytes) {
  let binary = "";
  const chunk = 0x8000;
  for (let i = 0; i < bytes.length; i += chunk) {
    binary += String.fromCharCode(...bytes.subarray(i, i + chunk));
  }
  return btoa(binary).replace(/\+/g, "-").replace(/\//g, "_").replace(/=+$/, "");
}

export function base64UrlToBytes(str) {
  if (typeof str !== "string" || str.length === 0) {
    throw new Error("Empty base64url payload.");
  }
  if (str.length > MAX_ENCODED_CHARS) {
    throw new Error(`Encoded payload exceeds ${MAX_ENCODED_CHARS.toLocaleString()} character limit.`);
  }
  if (!BASE64URL_RE.test(str)) {
    throw new Error("Invalid characters in base64url payload.");
  }
  const stripped = str.replace(/=+$/, "");
  if (stripped.length % 4 === 1) {
    throw new Error("Truncated base64url payload.");
  }
  const padLen = (4 - (stripped.length % 4)) % 4;
  const standard = stripped.replace(/-/g, "+").replace(/_/g, "/") + "=".repeat(padLen);
  const binary = atob(standard);
  const out = new Uint8Array(binary.length);
  for (let i = 0; i < binary.length; i++) {
    out[i] = binary.charCodeAt(i);
  }
  return out;
}

async function readStreamWithLimit(readable, maxBytes) {
  const reader = readable.getReader();
  const chunks = [];
  let total = 0;
  try {
    while (true) {
      const { value, done } = await reader.read();
      if (done) break;
      const chunk = value instanceof Uint8Array ? value : new Uint8Array(value);
      total += chunk.byteLength;
      if (total > maxBytes) {
        try {
          await reader.cancel();
        } catch {
          // Ignore cancellation errors when aborting oversized stream.
        }
        throw new Error(`Decompressed source exceeds ${Math.round(maxBytes / 1024)} KB safety limit.`);
      }
      chunks.push(chunk);
    }
  } finally {
    reader.releaseLock();
  }
  const out = new Uint8Array(total);
  let offset = 0;
  for (const chunk of chunks) {
    out.set(chunk, offset);
    offset += chunk.byteLength;
  }
  return out;
}

async function deflateRaw(bytes) {
  if (typeof CompressionStream !== "function") {
    return null;
  }
  const cs = new CompressionStream("deflate-raw");
  const writer = cs.writable.getWriter();
  const writePromise = writer.write(bytes).then(() => writer.close());
  const readPromise = readStreamWithLimit(cs.readable, MAX_CODE_BYTES);
  const [, compressed] = await Promise.all([writePromise, readPromise]);
  return compressed;
}

async function inflateRaw(bytes, maxBytes = MAX_CODE_BYTES) {
  if (typeof DecompressionStream !== "function") {
    throw new Error("This browser does not support DecompressionStream('deflate-raw').");
  }
  const ds = new DecompressionStream("deflate-raw");
  const writer = ds.writable.getWriter();
  // Drain readable concurrently so backpressure never deadlocks on large streams.
  const readPromise = readStreamWithLimit(ds.readable, maxBytes);
  // Prevent unhandled rejection if readPromise rejects before write completes.
  const writePromise = writer
    .write(bytes)
    .then(() => writer.close())
    .catch((err) => {
      // If reader cancelled because of size cap, ignore downstream write abort.
      return err;
    });
  const decompressed = await readPromise;
  await writePromise;
  return decompressed;
}

/**
 * Extract raw `code` parameter value from a URL hash string (e.g. `#code=z:...`
 * or `#foo=1&code=b:...`), or return `null` if no `code` key is present.
 */
export function extractCodeParam(hash) {
  if (typeof hash !== "string" || !hash) return null;
  const trimmed = hash.startsWith("#") ? hash.slice(1) : hash;
  if (!trimmed) return null;
  for (const part of trimmed.split("&")) {
    const eq = part.indexOf("=");
    if (eq === -1) continue;
    const key = part.slice(0, eq).trim();
    if (key === "code") {
      const rawVal = part.slice(eq + 1).trim();
      try {
        return decodeURIComponent(rawVal);
      } catch {
        return rawVal;
      }
    }
  }
  return null;
}

/**
 * Decode a `#code=...` URL hash into UTF-8 Partdown source.
 * Returns `{ present: false }` if the hash does not contain `code=`.
 * Returns `{ present: true, source, encoding }` on success, or throws on invalid input.
 */
export async function decodeCodeHash(hash, { maxBytes = MAX_CODE_BYTES } = {}) {
  const value = extractCodeParam(hash);
  if (value === null) {
    return { present: false, source: null, encoding: null };
  }
  if (!value) {
    throw new Error("URL hash `#code=` is empty.");
  }
  if (value.length > MAX_ENCODED_CHARS + 16) {
    throw new Error(`Encoded payload exceeds ${MAX_ENCODED_CHARS.toLocaleString()} character limit.`);
  }

  let mode = "b";
  let payload = value;
  if (value.startsWith("z:")) {
    mode = "z";
    payload = value.slice(2);
  } else if (value.startsWith("b:")) {
    mode = "b";
    payload = value.slice(2);
  } else if (value.includes(":")) {
    const prefix = value.slice(0, value.indexOf(":")).slice(0, 16);
    throw new Error(`Unsupported #code= encoding prefix '${prefix}:' (expected 'z:' or 'b:').`);
  }

  const rawBytes = base64UrlToBytes(payload);
  let utf8Bytes;
  if (mode === "z") {
    if (rawBytes.byteLength > maxBytes) {
      throw new Error(`Compressed payload exceeds ${Math.round(maxBytes / 1024)} KB safety limit.`);
    }
    utf8Bytes = await inflateRaw(rawBytes, maxBytes);
  } else {
    if (rawBytes.byteLength > maxBytes) {
      throw new Error(`Decoded source exceeds ${Math.round(maxBytes / 1024)} KB safety limit.`);
    }
    utf8Bytes = rawBytes;
  }

  const decoder = new TextDecoder("utf-8", { fatal: true });
  const source = decoder.decode(utf8Bytes);
  return { present: true, source, encoding: mode };
}

/**
 * Encode Partdown source into a compact `#code=z:...` (or `#code=b:...` fallback)
 * URL hash fragment.
 */
export async function encodeCodeHash(source, { preferDeflate = true, maxBytes = MAX_CODE_BYTES } = {}) {
  const text = String(source ?? "");
  const utf8Bytes = new TextEncoder().encode(text);
  if (utf8Bytes.byteLength > maxBytes) {
    throw new Error(`Source exceeds ${Math.round(maxBytes / 1024)} KB share-link limit.`);
  }
  if (preferDeflate) {
    try {
      const deflated = await deflateRaw(utf8Bytes);
      if (deflated) {
        return `#code=z:${bytesToBase64Url(deflated)}`;
      }
    } catch {
      // Fall back to plain base64url when deflate-raw is unavailable.
    }
  }
  return `#code=b:${bytesToBase64Url(utf8Bytes)}`;
}

/**
 * Extract a display title from `part "..."` or `assembly "..."` header if present.
 */
export function extractPartTitle(source) {
  const m = /^\s*(?:part|assembly)\s+"([^"\n]{1,80})"/m.exec(String(source || ""));
  return m ? m[1] : null;
}
