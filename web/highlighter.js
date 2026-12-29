// Lightweight zero-dependency syntax highlighter for Partdown 2 & 3.

const KEYWORDS = new Set([
  "partdown", "part", "assembly", "param", "let", "sketch", "on", "frame",
  "datum", "tolerance", "material", "color", "made", "by", "then", "or",
  "as", "check", "in", "use", "joint", "pose", "mass", "bought",
  "planned", "designation", "true", "false",
]);

const BUILTINS = new Set([
  "extrude", "cut", "revolve", "loft", "sweep", "tube", "hole", "shell",
  "fillet", "chamfer", "draft", "offset", "move", "delete", "skin",
  "sculpt", "slab", "ball", "limb", "rect", "circle", "ellipse", "ngon",
  "slot", "polygon", "path", "line", "arc", "spline", "stroke", "text",
  "formula", "repeat", "spin", "mirror", "turn", "round", "row", "grid",
  "ring", "spread", "helix", "place", "axis", "edges", "face", "size",
  "position", "import", "outline", "plot", "sin", "cos", "tan", "asin",
  "acos", "atan", "atan2", "sqrt", "abs", "min", "max", "floor", "pi",
  "no_collisions", "clearance", "min_wall",
]);

const TYPES_UNITS = new Set([
  "length", "angle", "count", "ratio", "mm", "cm", "m", "inch", "deg",
  "rad", "g", "kg", "MPa", "GPa", "xy", "xz", "yz", "cw", "ccw",
  "inside", "outside", "both", "sans", "serif", "center", "left", "right",
  "top", "bottom", "front", "back", "start", "end", "sides", "walls",
  "wall", "floor",
]);

function escapeHtml(text) {
  return text
    .replace(/&/g, "&amp;")
    .replace(/</g, "&lt;")
    .replace(/>/g, "&gt;");
}

/**
 * Highlight Partdown source text into safe HTML spans while preserving exact
 * character positions so it overlays cleanly beneath a transparent textarea.
 */
export function highlightPartdown(source) {
  let out = "";
  let i = 0;
  const n = source.length;

  while (i < n) {
    const ch = source[i];

    // Line comment
    if (ch === "/" && source[i + 1] === "/") {
      let j = i + 2;
      while (j < n && source[j] !== "\n") j++;
      out += `<span class="tok-comment">${escapeHtml(source.slice(i, j))}</span>`;
      i = j;
      continue;
    }

    // String literal
    if (ch === '"') {
      let j = i + 1;
      while (j < n && source[j] !== '"' && source[j] !== "\n") {
        if (source[j] === "\\" && j + 1 < n && source[j + 1] !== "\n") j += 2;
        else j++;
      }
      if (j < n && source[j] === '"') j++;
      out += `<span class="tok-string">${escapeHtml(source.slice(i, j))}</span>`;
      i = j;
      continue;
    }

    // Number literal
    if (
      (ch >= "0" && ch <= "9") ||
      (ch === "." && i + 1 < n && source[i + 1] >= "0" && source[i + 1] <= "9")
    ) {
      let j = i;
      while (j < n && source[j] >= "0" && source[j] <= "9") j++;
      if (j < n && source[j] === "." && source[j + 1] !== ".") {
        j++;
        while (j < n && source[j] >= "0" && source[j] <= "9") j++;
      }
      out += `<span class="tok-number">${source.slice(i, j)}</span>`;
      i = j;
      continue;
    }

    // Identifier / keyword / named arg / unit
    if ((ch >= "a" && ch <= "z") || (ch >= "A" && ch <= "Z") || ch === "_") {
      let j = i + 1;
      while (
        j < n &&
        ((source[j] >= "a" && source[j] <= "z") ||
          (source[j] >= "A" && source[j] <= "Z") ||
          (source[j] >= "0" && source[j] <= "9") ||
          source[j] === "_")
      ) {
        j++;
      }
      const word = source.slice(i, j);
      const next = source[j];
      if (next === ":" && !KEYWORDS.has(word)) {
        out += `<span class="tok-arg">${word}</span>`;
      } else if (KEYWORDS.has(word)) {
        out += `<span class="tok-keyword">${word}</span>`;
      } else if (BUILTINS.has(word)) {
        out += `<span class="tok-builtin">${word}</span>`;
      } else if (TYPES_UNITS.has(word)) {
        out += `<span class="tok-type">${word}</span>`;
      } else {
        out += escapeHtml(word);
      }
      i = j;
      continue;
    }

    // Multi-char operators
    if (
      (ch === "." && source[i + 1] === ".") ||
      (ch === "<" && source[i + 1] === "=") ||
      (ch === ">" && source[i + 1] === "=")
    ) {
      out += `<span class="tok-op">${escapeHtml(source.slice(i, i + 2))}</span>`;
      i += 2;
      continue;
    }

    if ("+-*/&=:()[]{},.".includes(ch)) {
      out += `<span class="tok-punct">${escapeHtml(ch)}</span>`;
      i++;
      continue;
    }

    out += escapeHtml(ch);
    i++;
  }

  // Ensure a trailing newline renders with identical scroll height to textarea.
  if (source.endsWith("\n")) {
    out += " ";
  }
  return out;
}
