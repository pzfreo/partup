// Dependency-free WebGL2 CAD 3D Viewport (Z-up) for PartUp B-rep meshes.
// Supports smooth per-face studio shading, crisp B-rep feature edges, X-Ray,
// technical line art, live X/Y/Z section clipping, perspective/orthographic
// cameras, adaptive ground grid, bounding box, named frames, multi-touch
// orbit/pinch-zoom, context-loss recovery, and a 3D orientation gizmo.

const MESH_VS = `#version 300 es
precision highp float;

layout(location = 0) in vec3 aPosition;
layout(location = 1) in vec3 aNormal;

uniform mat4 uViewProj;
out vec3 vWorldPos;
out vec3 vNormal;

void main() {
  vWorldPos = aPosition;
  vNormal = aNormal;
  gl_Position = uViewProj * vec4(aPosition, 1.0);
}
`;

const MESH_FS = `#version 300 es
precision highp float;

in vec3 vWorldPos;
in vec3 vNormal;

uniform vec3 uCameraPos;
uniform vec3 uViewDir;    // Normalized eye -> target reversed (points toward camera) for ortho
uniform int uOrtho;       // 0 = perspective, 1 = orthographic
uniform vec3 uBaseColor;
uniform vec3 uCutColor;
uniform int uMode;        // 0=shaded+edges, 1=shaded, 2=xray, 3=lineart
uniform int uClipAxis;    // 0=none, 1=x, 2=y, 3=z
uniform float uClipOffset;
uniform float uClipSign;  // +1 keeps <= offset, -1 keeps >= offset

out vec4 fragColor;

void main() {
  if (uClipAxis > 0) {
    float coord = uClipAxis == 1 ? vWorldPos.x : (uClipAxis == 2 ? vWorldPos.y : vWorldPos.z);
    if ((coord - uClipOffset) * uClipSign > 0.0) {
      discard;
    }
  }

  vec3 N = normalize(vNormal);
  vec3 V = uOrtho == 1 ? normalize(uViewDir) : normalize(uCameraPos - vWorldPos);
  bool front = gl_FrontFacing;
  if (!front) N = -N;

  if (uMode == 3) {
    // Technical line-art fill (clean paper tone with gentle depth shading)
    float ndl = max(dot(N, normalize(vec3(0.45, -0.55, 0.72))), 0.0);
    vec3 col = front
      ? mix(vec3(0.89, 0.92, 0.95), vec3(0.97, 0.98, 0.99), ndl)
      : vec3(0.82, 0.85, 0.88);
    fragColor = vec4(col, 1.0);
    return;
  }

  vec3 albedo = front ? uBaseColor : (uClipAxis > 0 ? uCutColor : uBaseColor * 0.62);

  // 3-point CAD studio lighting (Z-up)
  vec3 keyDir = normalize(vec3(0.55, -0.68, 0.78));
  vec3 fillDir = normalize(vec3(-0.72, 0.45, 0.35));
  vec3 rimDir = normalize(vec3(-0.25, 0.82, -0.45));

  float keyDiff = max(dot(N, keyDir), 0.0);
  float fillDiff = max(dot(N, fillDir), 0.0);
  float rimDiff = max(dot(N, rimDir), 0.0);

  // Hemisphere ambient (cool sky from +Z, warm slate bounce from -Z)
  float hemi = 0.5 * N.z + 0.5;
  vec3 ambient = mix(vec3(0.24, 0.27, 0.32), vec3(0.42, 0.48, 0.56), hemi);

  vec3 H = normalize(keyDir + V);
  float spec = pow(max(dot(N, H), 0.0), 44.0) * (front ? 0.30 : 0.08);
  float fresnel = pow(1.0 - max(dot(N, V), 0.0), 3.0) * 0.14;

  vec3 lit = albedo * (ambient + keyDiff * 0.68 + fillDiff * 0.24 + rimDiff * 0.14)
           + vec3(0.92, 0.96, 1.0) * (spec + fresnel);

  if (uMode == 2) {
    // Translucent X-Ray shading with bright rim so bores and shells pop
    float alpha = clamp(0.22 + (1.0 - abs(dot(N, V))) * 0.38, 0.18, 0.62);
    fragColor = vec4(lit * 1.08, alpha);
    return;
  }

  // Soft filmic tone-curve clamp
  lit = lit / (lit + vec3(0.18)) * 1.15;
  fragColor = vec4(clamp(lit, 0.0, 1.0), 1.0);
}
`;

const LINE_VS = `#version 300 es
precision highp float;

layout(location = 0) in vec3 aPosition;
layout(location = 1) in vec4 aColor;

uniform mat4 uViewProj;
uniform float uUseVertexColor;
uniform vec4 uFlatColor;

out vec3 vWorldPos;
out vec4 vColor;

void main() {
  vWorldPos = aPosition;
  vColor = mix(uFlatColor, aColor, uUseVertexColor);
  gl_Position = uViewProj * vec4(aPosition, 1.0);
}
`;

const LINE_FS = `#version 300 es
precision highp float;

in vec3 vWorldPos;
in vec4 vColor;

uniform int uClipAxis;
uniform float uClipOffset;
uniform float uClipSign;

out vec4 fragColor;

void main() {
  if (uClipAxis > 0) {
    float coord = uClipAxis == 1 ? vWorldPos.x : (uClipAxis == 2 ? vWorldPos.y : vWorldPos.z);
    if ((coord - uClipOffset) * uClipSign > 0.0) {
      discard;
    }
  }
  fragColor = vColor;
}
`;

function mat4Multiply(a, b) {
  const out = new Float32Array(16);
  for (let c = 0; c < 4; c++) {
    const b0 = b[c * 4], b1 = b[c * 4 + 1], b2 = b[c * 4 + 2], b3 = b[c * 4 + 3];
    out[c * 4]     = a[0] * b0 + a[4] * b1 + a[8]  * b2 + a[12] * b3;
    out[c * 4 + 1] = a[1] * b0 + a[5] * b1 + a[9]  * b2 + a[13] * b3;
    out[c * 4 + 2] = a[2] * b0 + a[6] * b1 + a[10] * b2 + a[14] * b3;
    out[c * 4 + 3] = a[3] * b0 + a[7] * b1 + a[11] * b2 + a[15] * b3;
  }
  return out;
}

function mat4Perspective(fovyRad, aspect, near, far) {
  const f = 1.0 / Math.tan(fovyRad * 0.5);
  const nf = 1.0 / (near - far);
  const out = new Float32Array(16);
  out[0] = f / aspect;
  out[5] = f;
  out[10] = (far + near) * nf;
  out[11] = -1;
  out[14] = 2 * far * near * nf;
  return out;
}

function mat4Ortho(left, right, bottom, top, near, far) {
  const out = new Float32Array(16);
  const lr = 1 / (left - right);
  const bt = 1 / (bottom - top);
  const nf = 1 / (near - far);
  out[0] = -2 * lr;
  out[5] = -2 * bt;
  out[10] = 2 * nf;
  out[12] = (left + right) * lr;
  out[13] = (top + bottom) * bt;
  out[14] = (far + near) * nf;
  out[15] = 1;
  return out;
}

function mat4LookAt(eye, target, up) {
  let zx = eye[0] - target[0], zy = eye[1] - target[1], zz = eye[2] - target[2];
  let len = Math.hypot(zx, zy, zz) || 1;
  zx /= len; zy /= len; zz /= len;

  let xx = up[1] * zz - up[2] * zy;
  let xy = up[2] * zx - up[0] * zz;
  let xz = up[0] * zy - up[1] * zx;
  len = Math.hypot(xx, xy, xz);
  if (len < 1e-6) {
    xx = 1; xy = 0; xz = 0;
  } else {
    xx /= len; xy /= len; xz /= len;
  }

  const yx = zy * xz - zz * xy;
  const yy = zz * xx - zx * xz;
  const yz = zx * xy - zy * xx;

  const out = new Float32Array(16);
  out[0] = xx; out[4] = xy; out[8]  = xz; out[12] = -(xx * eye[0] + xy * eye[1] + xz * eye[2]);
  out[1] = yx; out[5] = yy; out[9]  = yz; out[13] = -(yx * eye[0] + yy * eye[1] + yz * eye[2]);
  out[2] = zx; out[6] = zy; out[10] = zz; out[14] = -(zx * eye[0] + zy * eye[1] + zz * eye[2]);
  out[3] = 0;  out[7] = 0;  out[11] = 0;  out[15] = 1;
  return out;
}

function parseHexColor(hex) {
  if (typeof hex !== "string") return null;
  const m = hex.trim().match(/^#([0-9a-fA-F]{6})$/);
  if (!m) return null;
  const v = parseInt(m[1], 16);
  return [((v >> 16) & 255) / 255, ((v >> 8) & 255) / 255, (v & 255) / 255];
}

function compileShader(gl, type, src) {
  const s = gl.createShader(type);
  gl.shaderSource(s, src);
  gl.compileShader(s);
  if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) {
    const info = gl.getShaderInfoLog(s);
    gl.deleteShader(s);
    throw new Error(`Shader compile error: ${info}`);
  }
  return s;
}

function createProgram(gl, vsSrc, fsSrc) {
  const p = gl.createProgram();
  const vs = compileShader(gl, gl.VERTEX_SHADER, vsSrc);
  const fs = compileShader(gl, gl.FRAGMENT_SHADER, fsSrc);
  gl.attachShader(p, vs);
  gl.attachShader(p, fs);
  gl.linkProgram(p);
  gl.deleteShader(vs);
  gl.deleteShader(fs);
  if (!gl.getProgramParameter(p, gl.LINK_STATUS)) {
    throw new Error(`Program link error: ${gl.getProgramInfoLog(p)}`);
  }
  return p;
}

export class CadViewport {
  constructor(canvas, gizmoCanvas, { onContextChange } = {}) {
    this.canvas = canvas;
    this.gizmoCanvas = gizmoCanvas;
    this.gizmoCtx = gizmoCanvas ? gizmoCanvas.getContext("2d") : null;
    this.onContextChange = typeof onContextChange === "function" ? onContextChange : null;

    const gl = canvas.getContext("webgl2", {
      antialias: true,
      alpha: false,
      preserveDrawingBuffer: false,
    });
    if (!gl) {
      throw new Error("WebGL2 is not supported in this browser.");
    }
    this.gl = gl;
    this.contextLost = false;

    // Cached CPU-side geometry for WebGL context-loss recovery
    this.cachedModel = null;

    // Scene state
    this.bboxMin = [-20, -20, 0];
    this.bboxMax = [20, 20, 20];
    this.modelRadius = 30;
    this.hasModel = false;
    this.frames = [];
    this.partColor = null;

    // Display options
    this.mode = "shaded-edges";
    this.orthographic = false;
    this.showGrid = true;
    this.showBbox = false;
    this.showFrames = true;
    this.usePartColor = true;
    this.clipAxis = 0;
    this.clipFraction = 0.5;
    this.clipSign = 1;

    // Camera state (Z-up spherical orbit)
    this.target = [0, 0, 5];
    this.azimuth = -Math.PI * 0.30;
    this.elevation = Math.PI * 0.21;
    this.distance = 80;
    this.goal = null;
    this.dirty = true;

    this._initGlResources();
    this._initGridBuffers();
    this._bindEvents();
    this._resize();

    this.resizeObserver = new ResizeObserver(() => this._resize());
    this.resizeObserver.observe(canvas.parentElement || canvas);

    this._startLoop();
  }

  _initGlResources() {
    const gl = this.gl;
    this.meshProg = createProgram(gl, MESH_VS, MESH_FS);
    this.lineProg = createProgram(gl, LINE_VS, LINE_FS);

    this.meshLoc = {
      uViewProj: gl.getUniformLocation(this.meshProg, "uViewProj"),
      uCameraPos: gl.getUniformLocation(this.meshProg, "uCameraPos"),
      uViewDir: gl.getUniformLocation(this.meshProg, "uViewDir"),
      uOrtho: gl.getUniformLocation(this.meshProg, "uOrtho"),
      uBaseColor: gl.getUniformLocation(this.meshProg, "uBaseColor"),
      uCutColor: gl.getUniformLocation(this.meshProg, "uCutColor"),
      uMode: gl.getUniformLocation(this.meshProg, "uMode"),
      uClipAxis: gl.getUniformLocation(this.meshProg, "uClipAxis"),
      uClipOffset: gl.getUniformLocation(this.meshProg, "uClipOffset"),
      uClipSign: gl.getUniformLocation(this.meshProg, "uClipSign"),
    };

    this.lineLoc = {
      uViewProj: gl.getUniformLocation(this.lineProg, "uViewProj"),
      uUseVertexColor: gl.getUniformLocation(this.lineProg, "uUseVertexColor"),
      uFlatColor: gl.getUniformLocation(this.lineProg, "uFlatColor"),
      uClipAxis: gl.getUniformLocation(this.lineProg, "uClipAxis"),
      uClipOffset: gl.getUniformLocation(this.lineProg, "uClipOffset"),
      uClipSign: gl.getUniformLocation(this.lineProg, "uClipSign"),
    };

    this.meshVao = gl.createVertexArray();
    this.posBuf = gl.createBuffer();
    this.normBuf = gl.createBuffer();
    this.idxBuf = gl.createBuffer();
    this.indexCount = 0;

    this.edgeVao = gl.createVertexArray();
    this.edgeBuf = gl.createBuffer();
    this.edgeVertexCount = 0;

    this.gridVao = gl.createVertexArray();
    this.gridPosBuf = gl.createBuffer();
    this.gridColBuf = gl.createBuffer();
    this.gridVertexCount = 0;

    this.overlayVao = gl.createVertexArray();
    this.overlayPosBuf = gl.createBuffer();
    this.overlayColBuf = gl.createBuffer();
    this.overlayVertexCount = 0;
  }

  _uploadMeshBuffers(positions, normals, indices, edges) {
    if (this.contextLost) return;
    const gl = this.gl;

    gl.bindVertexArray(this.meshVao);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.posBuf);
    gl.bufferData(gl.ARRAY_BUFFER, positions, gl.STATIC_DRAW);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 0, 0);

    gl.bindBuffer(gl.ARRAY_BUFFER, this.normBuf);
    gl.bufferData(gl.ARRAY_BUFFER, normals, gl.STATIC_DRAW);
    gl.enableVertexAttribArray(1);
    gl.vertexAttribPointer(1, 3, gl.FLOAT, false, 0, 0);

    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, this.idxBuf);
    gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, indices, gl.STATIC_DRAW);
    this.indexCount = indices.length;

    gl.bindVertexArray(this.edgeVao);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.edgeBuf);
    gl.bufferData(gl.ARRAY_BUFFER, edges, gl.STATIC_DRAW);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 0, 0);
    gl.disableVertexAttribArray(1);
    this.edgeVertexCount = edges.length / 3;

    gl.bindVertexArray(null);
  }

  setModel({ positions, normals, indices, edges, bboxMin, bboxMax, color, frames, autoFit = false }) {
    this.cachedModel = { positions, normals, indices, edges };
    this._uploadMeshBuffers(positions, normals, indices, edges);

    this.bboxMin = bboxMin || [-10, -10, 0];
    this.bboxMax = bboxMax || [10, 10, 10];
    const dx = this.bboxMax[0] - this.bboxMin[0];
    const dy = this.bboxMax[1] - this.bboxMin[1];
    const dz = this.bboxMax[2] - this.bboxMin[2];
    this.modelRadius = Math.max(Math.hypot(dx, dy, dz) * 0.5, 1.0);
    this.partColor = parseHexColor(color);
    this.frames = Array.isArray(frames) ? frames : [];

    const firstModel = !this.hasModel;
    this.hasModel = indices.length > 0;

    this._initGridBuffers();
    this._rebuildOverlays();

    if (firstModel || autoFit) {
      this.fitView(!firstModel);
    }
    this.dirty = true;
  }

  setMode(mode) {
    const prevLineArt = this.mode === "line-art";
    this.mode = mode;
    if (prevLineArt !== (mode === "line-art")) {
      this._rebuildOverlays();
    }
    this.dirty = true;
  }

  setOrthographic(flag) {
    this.orthographic = Boolean(flag);
    this.dirty = true;
  }

  setShowGrid(flag) {
    this.showGrid = Boolean(flag);
    this.dirty = true;
  }

  setShowBbox(flag) {
    this.showBbox = Boolean(flag);
    this._rebuildOverlays();
    this.dirty = true;
  }

  setShowFrames(flag) {
    this.showFrames = Boolean(flag);
    this._rebuildOverlays();
    this.dirty = true;
  }

  setUsePartColor(flag) {
    this.usePartColor = Boolean(flag);
    this.dirty = true;
  }

  setClip(axis, fraction, sign) {
    this.clipAxis = axis;
    this.clipFraction = fraction;
    this.clipSign = sign;
    this.dirty = true;
  }

  getClipWorldOffset() {
    if (this.clipAxis === 0) return 0;
    const idx = this.clipAxis - 1;
    const lo = this.bboxMin[idx];
    const hi = this.bboxMax[idx];
    const pad = Math.max((hi - lo) * 0.02, 0.1);
    return (lo - pad) + (hi - lo + 2 * pad) * this.clipFraction;
  }

  fitView(animate = true) {
    const cx = (this.bboxMin[0] + this.bboxMax[0]) * 0.5;
    const cy = (this.bboxMin[1] + this.bboxMax[1]) * 0.5;
    const cz = (this.bboxMin[2] + this.bboxMax[2]) * 0.5;
    const dist = this.modelRadius * 2.55;
    if (animate) {
      this.goal = {
        target: [cx, cy, cz],
        azimuth: this.azimuth,
        elevation: this.elevation,
        distance: dist,
      };
    } else {
      this.target = [cx, cy, cz];
      this.distance = dist;
      this.goal = null;
    }
    this.dirty = true;
  }

  setViewPreset(preset, animate = true) {
    const cx = (this.bboxMin[0] + this.bboxMax[0]) * 0.5;
    const cy = (this.bboxMin[1] + this.bboxMax[1]) * 0.5;
    const cz = (this.bboxMin[2] + this.bboxMax[2]) * 0.5;
    const dist = this.modelRadius * 2.55;

    const presets = {
      iso: [-Math.PI * 0.30, Math.PI * 0.21],
      "iso-back": [Math.PI * 0.70, Math.PI * 0.21],
      front: [-Math.PI * 0.5, 0.001],
      back: [Math.PI * 0.5, 0.001],
      right: [0.0, 0.001],
      left: [Math.PI, 0.001],
      top: [-Math.PI * 0.5, Math.PI * 0.499],
      bottom: [-Math.PI * 0.5, -Math.PI * 0.499],
    };
    const angles = presets[preset];
    if (!angles) {
      this.fitView(animate);
      return;
    }
    if (animate) {
      this.goal = {
        target: [cx, cy, cz],
        azimuth: angles[0],
        elevation: angles[1],
        distance: dist,
      };
    } else {
      this.target = [cx, cy, cz];
      this.azimuth = angles[0];
      this.elevation = angles[1];
      this.distance = dist;
      this.goal = null;
    }
    this.dirty = true;
  }

  getState() {
    const axisNames = ["off", "x", "y", "z"];
    return {
      mode: this.mode,
      orthographic: this.orthographic,
      showGrid: this.showGrid,
      showBbox: this.showBbox,
      showFrames: this.showFrames,
      usePartColor: this.usePartColor,
      contextLost: this.contextLost,
      clip: {
        axis: axisNames[this.clipAxis] || "off",
        fraction: this.clipFraction,
        flip: this.clipSign < 0,
        offsetMm: this.clipAxis > 0 ? this.getClipWorldOffset() : null,
      },
    };
  }

  capturePngDataUrl() {
    if (this.contextLost || this.canvas.width === 0 || this.canvas.height === 0) {
      return { width: 0, height: 0, dataUrl: "" };
    }
    if (this.goal) {
      this.azimuth = this.goal.azimuth;
      this.elevation = this.goal.elevation;
      this.distance = this.goal.distance;
      this.target = [...this.goal.target];
      this.goal = null;
    }
    this._render();
    this.dirty = false;
    return {
      width: this.canvas.width,
      height: this.canvas.height,
      dataUrl: this.canvas.toDataURL("image/png"),
    };
  }

  _initGridBuffers() {
    if (this.contextLost) return;
    const gl = this.gl;
    const span = Math.max(this.modelRadius * 3.0, 40);
    const rawStep = span / 14;
    const mag = Math.pow(10, Math.floor(Math.log10(rawStep)));
    const norm = rawStep / mag;
    const step = (norm < 1.5 ? 1 : norm < 3.5 ? 2 : norm < 7.5 ? 5 : 10) * mag;
    const halfCount = Math.max(6, Math.min(24, Math.ceil(span / step)));
    const extent = halfCount * step;
    // Slight negative Z bias prevents coplanar Z-fighting with bottom faces resting on z = 0.
    const z0 = Math.min(0, this.bboxMin[2]) - Math.max(1e-3, this.modelRadius * 5e-4);

    const pos = [];
    const col = [];
    const pushSeg = (ax, ay, az, bx, by, bz, r, g, b, a) => {
      pos.push(ax, ay, az, bx, by, bz);
      col.push(r, g, b, a, r, g, b, a);
    };

    for (let i = -halfCount; i <= halfCount; i++) {
      const v = i * step;
      const major = i % 5 === 0;
      if (i === 0) continue;
      const c = major ? 0.36 : 0.25;
      const a = major ? 0.50 : 0.28;
      pushSeg(-extent, v, z0, extent, v, z0, c, c + 0.03, c + 0.07, a);
      pushSeg(v, -extent, z0, v, extent, z0, c, c + 0.03, c + 0.07, a);
    }

    pushSeg(-extent, 0, z0, extent, 0, z0, 0.72, 0.30, 0.30, 0.65);
    pushSeg(0, -extent, z0, 0, extent, z0, 0.28, 0.68, 0.42, 0.65);

    const axisLen = Math.max(step * 2.0, this.modelRadius * 0.45);
    pushSeg(0, 0, z0, 0, 0, z0 + axisLen, 0.30, 0.56, 0.90, 0.72);

    gl.bindVertexArray(this.gridVao);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.gridPosBuf);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(pos), gl.STATIC_DRAW);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 0, 0);

    gl.bindBuffer(gl.ARRAY_BUFFER, this.gridColBuf);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(col), gl.STATIC_DRAW);
    gl.enableVertexAttribArray(1);
    gl.vertexAttribPointer(1, 4, gl.FLOAT, false, 0, 0);
    gl.bindVertexArray(null);

    this.gridVertexCount = pos.length / 3;
  }

  _rebuildOverlays() {
    if (this.contextLost) return;
    const gl = this.gl;
    const pos = [];
    const col = [];
    const pushSeg = (a, b, rgba) => {
      pos.push(a[0], a[1], a[2], b[0], b[1], b[2]);
      col.push(...rgba, ...rgba);
    };

    if (this.showBbox && this.hasModel) {
      const [x0, y0, z0] = this.bboxMin;
      const [x1, y1, z1] = this.bboxMax;
      // High-contrast color against both dark studio and light line-art backgrounds
      const c = this.mode === "line-art"
        ? [0.76, 0.36, 0.05, 0.90]
        : [0.96, 0.76, 0.28, 0.84];
      const corners = [
        [x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
        [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1],
      ];
      const pairs = [
        [0, 1], [1, 2], [2, 3], [3, 0],
        [4, 5], [5, 6], [6, 7], [7, 4],
        [0, 4], [1, 5], [2, 6], [3, 7],
      ];
      for (const [i, j] of pairs) pushSeg(corners[i], corners[j], c);
    }

    if (this.showFrames && this.frames.length > 0) {
      const len = Math.max(this.modelRadius * 0.26, 3.0);
      for (const f of this.frames) {
        const o = f.origin;
        const x = f.x;
        const z = f.z;
        const y = [
          z[1] * x[2] - z[2] * x[1],
          z[2] * x[0] - z[0] * x[2],
          z[0] * x[1] - z[1] * x[0],
        ];
        const addAxis = (axis, rgba) => {
          const mag = Math.hypot(axis[0], axis[1], axis[2]) || 1;
          pushSeg(
            o,
            [o[0] + (axis[0] / mag) * len, o[1] + (axis[1] / mag) * len, o[2] + (axis[2] / mag) * len],
            rgba
          );
        };
        addAxis(x, [0.92, 0.26, 0.26, 0.95]);
        addAxis(y, [0.18, 0.74, 0.40, 0.95]);
        addAxis(z, [0.20, 0.54, 0.94, 0.95]);
      }
    }

    gl.bindVertexArray(this.overlayVao);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.overlayPosBuf);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(pos), gl.STATIC_DRAW);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 0, 0);

    gl.bindBuffer(gl.ARRAY_BUFFER, this.overlayColBuf);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(col), gl.STATIC_DRAW);
    gl.enableVertexAttribArray(1);
    gl.vertexAttribPointer(1, 4, gl.FLOAT, false, 0, 0);
    gl.bindVertexArray(null);

    this.overlayVertexCount = pos.length / 3;
  }

  _resize() {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const rect = this.canvas.getBoundingClientRect();
    const w = Math.max(1, Math.round(rect.width * dpr));
    const h = Math.max(1, Math.round(rect.height * dpr));
    if (this.canvas.width !== w || this.canvas.height !== h) {
      this.canvas.width = w;
      this.canvas.height = h;
      if (!this.contextLost) {
        this.gl.viewport(0, 0, w, h);
      }
      this.dirty = true;
    }
    if (this.gizmoCanvas) {
      const gw = Math.round(92 * dpr);
      if (this.gizmoCanvas.width !== gw || this.gizmoCanvas.height !== gw) {
        this.gizmoCanvas.width = gw;
        this.gizmoCanvas.height = gw;
        this.dirty = true;
      }
    }
  }

  _cameraEye() {
    const ce = Math.cos(this.elevation);
    const se = Math.sin(this.elevation);
    const ca = Math.cos(this.azimuth);
    const sa = Math.sin(this.azimuth);
    return [
      this.target[0] + this.distance * ce * ca,
      this.target[1] + this.distance * ce * sa,
      this.target[2] + this.distance * se,
    ];
  }

  _pan(dxPx, dyPx) {
    const eye = this._cameraEye();
    let fx = this.target[0] - eye[0], fy = this.target[1] - eye[1], fz = this.target[2] - eye[2];
    const fl = Math.hypot(fx, fy, fz) || 1;
    fx /= fl; fy /= fl; fz /= fl;

    let rx = fy * 1 - fz * 0, ry = fz * 0 - fx * 1, rz = 0;
    let rl = Math.hypot(rx, ry, rz);
    if (rl < 1e-5) { rx = 1; ry = 0; rz = 0; }
    else { rx /= rl; ry /= rl; rz /= rl; }

    const ux = ry * fz - rz * fy;
    const uy = rz * fx - rx * fz;
    const uz = rx * fy - ry * fx;

    const h = Math.max(this.canvas.clientHeight, 1);
    const worldPerPx = (2.0 * this.distance * Math.tan((38 * Math.PI) / 360)) / h;
    this.target[0] += (-dxPx * rx + dyPx * ux) * worldPerPx;
    this.target[1] += (-dxPx * ry + dyPx * uy) * worldPerPx;
    this.target[2] += (-dxPx * rz + dyPx * uz) * worldPerPx;
    this.dirty = true;
  }

  _bindEvents() {
    const pointers = new Map();
    let singleMode = "orbit";
    let lastPinchDist = null;
    let lastPinchCenter = null;

    this.canvas.addEventListener("contextmenu", (e) => e.preventDefault());

    this.canvas.addEventListener("webglcontextlost", (e) => {
      e.preventDefault();
      this.contextLost = true;
      if (this.onContextChange) this.onContextChange(false);
    });

    this.canvas.addEventListener("webglcontextrestored", () => {
      this.contextLost = false;
      this._initGlResources();
      this.gl.viewport(0, 0, this.canvas.width, this.canvas.height);
      if (this.cachedModel) {
        const { positions, normals, indices, edges } = this.cachedModel;
        this._uploadMeshBuffers(positions, normals, indices, edges);
      }
      this._initGridBuffers();
      this._rebuildOverlays();
      this.dirty = true;
      if (this.onContextChange) this.onContextChange(true);
    });

    this.canvas.addEventListener("pointerdown", (e) => {
      this.goal = null;
      pointers.set(e.pointerId, { x: e.clientX, y: e.clientY });
      if (pointers.size === 1) {
        singleMode = (e.button === 2 || e.button === 1 || e.shiftKey) ? "pan" : "orbit";
        lastPinchDist = null;
        lastPinchCenter = null;
      } else if (pointers.size === 2) {
        const [a, b] = [...pointers.values()];
        lastPinchDist = Math.hypot(b.x - a.x, b.y - a.y);
        lastPinchCenter = [(a.x + b.x) * 0.5, (a.y + b.y) * 0.5];
      }
      this.canvas.setPointerCapture(e.pointerId);
    });

    this.canvas.addEventListener("pointermove", (e) => {
      const prev = pointers.get(e.pointerId);
      if (!prev) return;
      const dx = e.clientX - prev.x;
      const dy = e.clientY - prev.y;
      prev.x = e.clientX;
      prev.y = e.clientY;

      if (pointers.size === 1) {
        if (singleMode === "orbit") {
          this.azimuth -= dx * 0.008;
          this.elevation = Math.max(
            -Math.PI * 0.495,
            Math.min(Math.PI * 0.495, this.elevation + dy * 0.008)
          );
          this.dirty = true;
        } else {
          this._pan(dx, dy);
        }
      } else if (pointers.size >= 2) {
        const [a, b] = [...pointers.values()];
        const dist = Math.hypot(b.x - a.x, b.y - a.y);
        const center = [(a.x + b.x) * 0.5, (a.y + b.y) * 0.5];
        if (lastPinchDist && dist > 1) {
          const factor = lastPinchDist / dist;
          this.distance = Math.max(
            this.modelRadius * 0.25,
            Math.min(this.modelRadius * 28, this.distance * factor)
          );
          this.dirty = true;
        }
        if (lastPinchCenter) {
          this._pan(center[0] - lastPinchCenter[0], center[1] - lastPinchCenter[1]);
        }
        lastPinchDist = dist;
        lastPinchCenter = center;
      }
    });

    const stopPointer = (e) => {
      pointers.delete(e.pointerId);
      if (pointers.size < 2) {
        lastPinchDist = null;
        lastPinchCenter = null;
      }
      if (this.canvas.hasPointerCapture(e.pointerId)) {
        this.canvas.releasePointerCapture(e.pointerId);
      }
    };
    this.canvas.addEventListener("pointerup", stopPointer);
    this.canvas.addEventListener("pointercancel", stopPointer);

    this.canvas.addEventListener(
      "wheel",
      (e) => {
        e.preventDefault();
        this.goal = null;
        const factor = Math.exp(e.deltaY * 0.0014);
        this.distance = Math.max(
          this.modelRadius * 0.25,
          Math.min(this.modelRadius * 28, this.distance * factor)
        );
        this.dirty = true;
      },
      { passive: false }
    );

    this.canvas.addEventListener("dblclick", () => this.fitView(true));
  }

  _startLoop() {
    const TAU = Math.PI * 2;
    const tick = () => {
      if (this.goal) {
        const k = 0.22;
        const g = this.goal;
        // Euclidean modulo ensures shortest rotation path even after multi-turn orbits.
        const da = ((((g.azimuth - this.azimuth + Math.PI) % TAU) + TAU) % TAU) - Math.PI;
        this.azimuth += da * k;
        this.elevation += (g.elevation - this.elevation) * k;
        this.distance += (g.distance - this.distance) * k;
        for (let i = 0; i < 3; i++) {
          this.target[i] += (g.target[i] - this.target[i]) * k;
        }
        const remaining =
          Math.abs(da) +
          Math.abs(g.elevation - this.elevation) +
          Math.abs(g.distance - this.distance) / Math.max(this.modelRadius, 1) +
          Math.hypot(
            g.target[0] - this.target[0],
            g.target[1] - this.target[1],
            g.target[2] - this.target[2]
          ) / Math.max(this.modelRadius, 1);
        if (remaining < 1e-3) {
          this.azimuth = g.azimuth;
          this.elevation = g.elevation;
          this.distance = g.distance;
          this.target = [...g.target];
          this.goal = null;
        }
        this.dirty = true;
      }

      if (this.dirty && !this.contextLost) {
        this._render();
        this.dirty = false;
      }
      requestAnimationFrame(tick);
    };
    requestAnimationFrame(tick);
  }

  _render() {
    if (this.contextLost) return;
    const gl = this.gl;
    const isLineArt = this.mode === "line-art";
    if (isLineArt) {
      gl.clearColor(0.95, 0.96, 0.98, 1.0);
    } else {
      gl.clearColor(0.085, 0.105, 0.135, 1.0);
    }
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.enable(gl.DEPTH_TEST);
    gl.depthFunc(gl.LEQUAL);

    const aspect = this.canvas.width / Math.max(this.canvas.height, 1);
    const eye = this._cameraEye();
    const view = mat4LookAt(eye, this.target, [0, 0, 1]);

    // Direction from target toward camera for orthographic specular/Fresnel shading
    let vdx = eye[0] - this.target[0];
    let vdy = eye[1] - this.target[1];
    let vdz = eye[2] - this.target[2];
    const vdl = Math.hypot(vdx, vdy, vdz) || 1;
    vdx /= vdl; vdy /= vdl; vdz /= vdl;

    let proj;
    if (this.orthographic) {
      const halfH = this.distance * Math.tan((38 * Math.PI) / 360);
      const halfW = halfH * aspect;
      // Symmetric negative/positive near/far prevents front clipping on deep ortho zoom.
      const orthoDepth = Math.max(this.distance * 10, this.modelRadius * 20);
      proj = mat4Ortho(-halfW, halfW, -halfH, halfH, -orthoDepth, orthoDepth);
    } else {
      const near = Math.max(this.distance * 0.004, 0.05);
      const far = Math.max(this.distance * 25, this.modelRadius * 50);
      proj = mat4Perspective((38 * Math.PI) / 180, aspect, near, far);
    }
    const viewProj = mat4Multiply(proj, view);
    const clipOffset = this.getClipWorldOffset();

    // 1. Ground grid (translucent, no depth write so it never Z-fights or occludes X-Ray edges)
    if (this.showGrid && this.gridVertexCount > 0) {
      gl.useProgram(this.lineProg);
      gl.uniformMatrix4fv(this.lineLoc.uViewProj, false, viewProj);
      gl.uniform1f(this.lineLoc.uUseVertexColor, 1.0);
      gl.uniform4f(this.lineLoc.uFlatColor, 0, 0, 0, 1);
      gl.uniform1i(this.lineLoc.uClipAxis, 0);
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      gl.depthMask(false);
      gl.bindVertexArray(this.gridVao);
      gl.drawArrays(gl.LINES, 0, this.gridVertexCount);
      gl.depthMask(true);
      gl.disable(gl.BLEND);
    }

    // 2. Solid mesh
    if (this.hasModel && this.indexCount > 0) {
      const modeCode =
        this.mode === "shaded-edges" ? 0
        : this.mode === "shaded" ? 1
        : this.mode === "xray" ? 2
        : 3;

      gl.useProgram(this.meshProg);
      gl.uniformMatrix4fv(this.meshLoc.uViewProj, false, viewProj);
      gl.uniform3fv(this.meshLoc.uCameraPos, eye);
      gl.uniform3f(this.meshLoc.uViewDir, vdx, vdy, vdz);
      gl.uniform1i(this.meshLoc.uOrtho, this.orthographic ? 1 : 0);
      const baseCol = (this.usePartColor && this.partColor) ? this.partColor : [0.35, 0.65, 0.85];
      gl.uniform3fv(this.meshLoc.uBaseColor, baseCol);
      gl.uniform3f(this.meshLoc.uCutColor, 0.86, 0.49, 0.31);
      gl.uniform1i(this.meshLoc.uMode, modeCode);
      gl.uniform1i(this.meshLoc.uClipAxis, this.clipAxis);
      gl.uniform1f(this.meshLoc.uClipOffset, clipOffset);
      gl.uniform1f(this.meshLoc.uClipSign, this.clipSign);

      gl.enable(gl.POLYGON_OFFSET_FILL);
      gl.polygonOffset(1.1, 1.1);
      gl.bindVertexArray(this.meshVao);

      if (modeCode === 2) {
        gl.enable(gl.BLEND);
        gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
        gl.depthMask(false);
        gl.drawElements(gl.TRIANGLES, this.indexCount, gl.UNSIGNED_INT, 0);
        gl.depthMask(true);
        gl.disable(gl.BLEND);
      } else {
        gl.drawElements(gl.TRIANGLES, this.indexCount, gl.UNSIGNED_INT, 0);
      }
      gl.disable(gl.POLYGON_OFFSET_FILL);
    }

    // 3. Crisp B-rep feature edges
    if (this.hasModel && this.edgeVertexCount > 0 && this.mode !== "shaded") {
      gl.useProgram(this.lineProg);
      gl.uniformMatrix4fv(this.lineLoc.uViewProj, false, viewProj);
      gl.uniform1f(this.lineLoc.uUseVertexColor, 0.0);
      if (isLineArt) {
        gl.uniform4f(this.lineLoc.uFlatColor, 0.08, 0.13, 0.20, 0.96);
      } else if (this.mode === "xray") {
        gl.uniform4f(this.lineLoc.uFlatColor, 0.72, 0.90, 1.0, 0.88);
      } else {
        gl.uniform4f(this.lineLoc.uFlatColor, 0.07, 0.14, 0.20, 0.88);
      }
      gl.uniform1i(this.lineLoc.uClipAxis, this.clipAxis);
      gl.uniform1f(this.lineLoc.uClipOffset, clipOffset);
      gl.uniform1f(this.lineLoc.uClipSign, this.clipSign);

      gl.enable(gl.BLEND);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      gl.bindVertexArray(this.edgeVao);
      gl.drawArrays(gl.LINES, 0, this.edgeVertexCount);
      gl.disable(gl.BLEND);
    }

    // 4. BBox & Named Frame triads
    if (this.overlayVertexCount > 0) {
      gl.useProgram(this.lineProg);
      gl.uniformMatrix4fv(this.lineLoc.uViewProj, false, viewProj);
      gl.uniform1f(this.lineLoc.uUseVertexColor, 1.0);
      gl.uniform1i(this.lineLoc.uClipAxis, 0);
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      gl.bindVertexArray(this.overlayVao);
      gl.drawArrays(gl.LINES, 0, this.overlayVertexCount);
      gl.disable(gl.BLEND);
    }

    gl.bindVertexArray(null);
    this._renderGizmo(view, isLineArt);
  }

  _renderGizmo(view, isLineArt) {
    const ctx = this.gizmoCtx;
    if (!ctx) return;
    const w = this.gizmoCanvas.width;
    const h = this.gizmoCanvas.height;
    const dpr = w / 92;
    ctx.clearRect(0, 0, w, h);

    const cx = w * 0.5;
    const cy = h * 0.5;
    const radius = 31 * dpr;

    ctx.beginPath();
    ctx.arc(cx, cy, 41 * dpr, 0, Math.PI * 2);
    ctx.fillStyle = isLineArt ? "rgba(255,255,255,0.82)" : "rgba(18,24,33,0.72)";
    ctx.fill();
    ctx.strokeStyle = isLineArt ? "rgba(20,32,46,0.16)" : "rgba(148,163,184,0.22)";
    ctx.lineWidth = dpr;
    ctx.stroke();

    const axes = [
      { label: "X", v: [1, 0, 0], color: "#f16060" },
      { label: "Y", v: [0, 1, 0], color: "#4ade80" },
      { label: "Z", v: [0, 0, 1], color: "#60a5fa" },
    ].map((a) => {
      const vx = view[0] * a.v[0] + view[4] * a.v[1] + view[8]  * a.v[2];
      const vy = view[1] * a.v[0] + view[5] * a.v[1] + view[9]  * a.v[2];
      const vz = view[2] * a.v[0] + view[6] * a.v[1] + view[10] * a.v[2];
      return { ...a, px: cx + vx * radius, py: cy - vy * radius, depth: vz };
    });

    axes.sort((a, b) => a.depth - b.depth);

    ctx.font = `600 ${Math.round(10 * dpr)}px ui-monospace, SFMono-Regular, Menlo, monospace`;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";

    for (const a of axes) {
      ctx.beginPath();
      ctx.moveTo(cx, cy);
      ctx.lineTo(a.px, a.py);
      ctx.strokeStyle = a.color;
      ctx.lineWidth = 2 * dpr;
      ctx.stroke();

      ctx.beginPath();
      ctx.arc(a.px, a.py, 7.5 * dpr, 0, Math.PI * 2);
      ctx.fillStyle = a.color;
      ctx.fill();

      ctx.fillStyle = "#0f172a";
      ctx.fillText(a.label, a.px, a.py + 0.5 * dpr);
    }
  }
}
