// small webgl engine for the presenter page: lit meshes, point clouds, orbit camera
//
// own renderer instead of three.js: the robot's network has no internet and the
// page only needs boxes, cylinders and points. world frame like the robot:
// x forward, y left, z up, metres

"use strict";

// --- 4x4 matrices, column major like webgl -------------------------------------
const M4 = {
  identity() {
    return new Float32Array([1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]);
  },
  multiply(a, b) {
    const o = new Float32Array(16);
    for (let c = 0; c < 4; c++) {
      for (let r = 0; r < 4; r++) {
        let s = 0;
        for (let k = 0; k < 4; k++) s += a[k * 4 + r] * b[c * 4 + k];
        o[c * 4 + r] = s;
      }
    }
    return o;
  },
  translation(x, y, z) {
    const m = M4.identity();
    m[12] = x; m[13] = y; m[14] = z;
    return m;
  },
  scaling(x, y, z) {
    const m = M4.identity();
    m[0] = x; m[5] = y; m[10] = z;
    return m;
  },
  // rotation about an arbitrary unit axis (rodrigues)
  rotation(ax, ay, az, angle) {
    const len = Math.hypot(ax, ay, az) || 1;
    const x = ax / len, y = ay / len, z = az / len;
    const c = Math.cos(angle), s = Math.sin(angle), t = 1 - c;
    return new Float32Array([
      t * x * x + c, t * x * y + s * z, t * x * z - s * y, 0,
      t * x * y - s * z, t * y * y + c, t * y * z + s * x, 0,
      t * x * z + s * y, t * y * z - s * x, t * z * z + c, 0,
      0, 0, 0, 1,
    ]);
  },
  perspective(fovy, aspect, near, far) {
    const f = 1 / Math.tan(fovy / 2), nf = 1 / (near - far);
    return new Float32Array([
      f / aspect, 0, 0, 0,
      0, f, 0, 0,
      0, 0, (far + near) * nf, -1,
      0, 0, 2 * far * near * nf, 0,
    ]);
  },
  lookAt(eye, target, up) {
    let zx = eye[0] - target[0], zy = eye[1] - target[1], zz = eye[2] - target[2];
    let l = Math.hypot(zx, zy, zz) || 1;
    zx /= l; zy /= l; zz /= l;
    let xx = up[1] * zz - up[2] * zy, xy = up[2] * zx - up[0] * zz, xz = up[0] * zy - up[1] * zx;
    l = Math.hypot(xx, xy, xz) || 1;
    xx /= l; xy /= l; xz /= l;
    const yx = zy * xz - zz * xy, yy = zz * xx - zx * xz, yz = zx * xy - zy * xx;
    return new Float32Array([
      xx, yx, zx, 0,
      xy, yy, zy, 0,
      xz, yz, zz, 0,
      -(xx * eye[0] + xy * eye[1] + xz * eye[2]),
      -(yx * eye[0] + yy * eye[1] + yz * eye[2]),
      -(zx * eye[0] + zy * eye[1] + zz * eye[2]),
      1,
    ]);
  },
  apply(m, x, y, z, w = 1) {
    return [
      m[0] * x + m[4] * y + m[8] * z + m[12] * w,
      m[1] * x + m[5] * y + m[9] * z + m[13] * w,
      m[2] * x + m[6] * y + m[10] * z + m[14] * w,
      m[3] * x + m[7] * y + m[11] * z + m[15] * w,
    ];
  },
};

function hexColor(hex) {
  const v = parseInt(hex.replace("#", ""), 16);
  return [((v >> 16) & 255) / 255, ((v >> 8) & 255) / 255, (v & 255) / 255];
}

// --- geometry builder: flat shaded triangles with colour and glow --------------
// vertex layout: position xyz, normal xyz, colour rgb, glow (0 lit, >0 emissive)
class Geometry {
  constructor() {
    this.data = [];
    this.stack = [M4.identity()];
  }

  get matrix() {
    return this.stack[this.stack.length - 1];
  }

  push(m) {
    this.stack.push(M4.multiply(this.matrix, m));
    return this;
  }

  pop() {
    this.stack.pop();
    return this;
  }

  tri(a, b, c, color, glow = 0) {
    const m = this.matrix;
    const pa = M4.apply(m, ...a), pb = M4.apply(m, ...b), pc = M4.apply(m, ...c);
    const ux = pb[0] - pa[0], uy = pb[1] - pa[1], uz = pb[2] - pa[2];
    const vx = pc[0] - pa[0], vy = pc[1] - pa[1], vz = pc[2] - pa[2];
    let nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
    const l = Math.hypot(nx, ny, nz) || 1;
    nx /= l; ny /= l; nz /= l;
    const [cr, cg, cb] = typeof color === "string" ? hexColor(color) : color;
    for (const p of [pa, pb, pc]) this.data.push(p[0], p[1], p[2], nx, ny, nz, cr, cg, cb, glow);
    return this;
  }

  quad(a, b, c, d, color, glow = 0) {
    this.tri(a, b, c, color, glow);
    this.tri(a, c, d, color, glow);
    return this;
  }

  // axis aligned box around a centre; faces may get their own colour
  box(cx, cy, cz, sx, sy, sz, color, glow = 0, faceColors = {}) {
    const x0 = cx - sx / 2, x1 = cx + sx / 2;
    const y0 = cy - sy / 2, y1 = cy + sy / 2;
    const z0 = cz - sz / 2, z1 = cz + sz / 2;
    const f = (k) => faceColors[k] || color;
    this.quad([x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1], f("front"), glow);
    this.quad([x0, y1, z0], [x0, y0, z0], [x0, y0, z1], [x0, y1, z1], f("back"), glow);
    this.quad([x0, y1, z0], [x0, y1, z1], [x1, y1, z1], [x1, y1, z0], f("left"), glow);
    this.quad([x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1], f("right"), glow);
    this.quad([x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1], f("top"), glow);
    this.quad([x0, y0, z0], [x0, y1, z0], [x1, y1, z0], [x1, y0, z0], f("bottom"), glow);
    return this;
  }

  // cylinder along a local axis ("x", "y" or "z") around a centre
  cylinder(axis, cx, cy, cz, radius, length, segments, color, capColor = color, glow = 0) {
    const pt = (a, h) => {
      const u = Math.cos(a) * radius, v = Math.sin(a) * radius;
      if (axis === "x") return [cx + h, cy + u, cz + v];
      if (axis === "y") return [cx + v, cy + h, cz + u];
      return [cx + u, cy + v, cz + h];
    };
    const c0 = axis === "x" ? [cx - length / 2, cy, cz] : axis === "y" ? [cx, cy - length / 2, cz] : [cx, cy, cz - length / 2];
    const c1 = axis === "x" ? [cx + length / 2, cy, cz] : axis === "y" ? [cx, cy + length / 2, cz] : [cx, cy, cz + length / 2];
    const h = length / 2;
    for (let i = 0; i < segments; i++) {
      const a0 = (i / segments) * Math.PI * 2, a1 = ((i + 1) / segments) * Math.PI * 2;
      this.quad(pt(a0, -h), pt(a1, -h), pt(a1, h), pt(a0, h), color, glow);
      this.tri(c1, pt(a0, h), pt(a1, h), capColor, glow);
      this.tri(c0, pt(a1, -h), pt(a0, -h), capColor, glow);
    }
    return this;
  }
}

// --- shaders ----------------------------------------------------------------------
const MESH_VS = `
attribute vec3 aPos; attribute vec3 aNormal; attribute vec4 aColor;
uniform mat4 uProj, uView, uModel;
varying vec3 vNormal; varying vec3 vWorld; varying vec4 vColor;
void main() {
  vec4 w = uModel * vec4(aPos, 1.0);
  vWorld = w.xyz;
  vNormal = (uModel * vec4(aNormal, 0.0)).xyz;
  vColor = aColor;
  gl_Position = uProj * uView * w;
}`;

const MESH_FS = `
precision mediump float;
varying vec3 vNormal; varying vec3 vWorld; varying vec4 vColor;
uniform vec3 uEye; uniform vec3 uRim;
void main() {
  if (vColor.a > 0.0) { gl_FragColor = vec4(vColor.rgb * (1.0 + vColor.a), 1.0); return; }
  vec3 n = normalize(vNormal);
  vec3 v = normalize(uEye - vWorld);
  vec3 key = normalize(vec3(0.5, 0.35, 0.8));
  vec3 fill = normalize(vec3(-0.6, -0.5, 0.3));
  float d = max(dot(n, key), 0.0);
  float f = max(dot(n, fill), 0.0) * 0.35;
  float hemi = 0.5 + 0.5 * n.z;
  vec3 amb = mix(vec3(0.09, 0.09, 0.10), vec3(0.19, 0.20, 0.24), hemi);
  float spec = pow(max(dot(reflect(-key, n), v), 0.0), 24.0) * 0.35;
  float rim = pow(1.0 - max(dot(n, v), 0.0), 4.0);
  vec3 c = vColor.rgb * (amb + d * vec3(1.0, 0.97, 0.92) + f * vec3(0.6, 0.75, 1.0)) + spec + rim * uRim;
  gl_FragColor = vec4(c, 1.0);
}`;

const POINT_VS = `
attribute vec3 aPos; attribute vec4 aColor;
uniform mat4 uProj, uView; uniform float uSize; uniform float uScale; uniform float uReveal;
varying vec4 vColor; varying float vEdge;
void main() {
  vec4 p = uView * vec4(aPos, 1.0);
  gl_Position = uProj * p;
  gl_PointSize = clamp(uSize * uScale / max(-p.z, 0.05), 1.5, 64.0);
  vColor = aColor;
  // reveal from the floor upwards: above the line hidden, just below it glowing
  vEdge = uReveal - aPos.z;
  if (vEdge < 0.0) gl_PointSize = 0.0;
}`;

const POINT_FS = `
precision mediump float;
varying vec4 vColor; varying float vEdge; uniform float uSoft;
void main() {
  if (vEdge < 0.0) discard;
  vec2 q = gl_PointCoord * 2.0 - 1.0;
  float r = dot(q, q);
  if (r > 1.0) discard;
  float a = mix(1.0, 1.0 - r, uSoft);
  float glow = clamp(1.0 - vEdge / 0.12, 0.0, 1.0);
  vec3 c = mix(vColor.rgb * (1.0 + uSoft * (1.0 - r)), vec3(0.0, 1.0, 0.725), glow);
  gl_FragColor = vec4(c, max(vColor.a * a, glow));
}`;

const FLAT_VS = `
attribute vec3 aPos; attribute vec4 aColor;
uniform mat4 uProj, uView, uModel;
varying vec4 vColor;
void main() { gl_Position = uProj * uView * uModel * vec4(aPos, 1.0); vColor = aColor; }`;

const FLAT_FS = `
precision mediump float;
varying vec4 vColor;
void main() { gl_FragColor = vColor; }`;

function compileProgram(gl, vs, fs) {
  const make = (type, src) => {
    const s = gl.createShader(type);
    gl.shaderSource(s, src);
    gl.compileShader(s);
    if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(s));
    return s;
  };
  const p = gl.createProgram();
  gl.attachShader(p, make(gl.VERTEX_SHADER, vs));
  gl.attachShader(p, make(gl.FRAGMENT_SHADER, fs));
  gl.linkProgram(p);
  if (!gl.getProgramParameter(p, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(p));
  const loc = {};
  const n = gl.getProgramParameter(p, gl.ACTIVE_ATTRIBUTES);
  for (let i = 0; i < n; i++) {
    const a = gl.getActiveAttrib(p, i);
    loc[a.name] = gl.getAttribLocation(p, a.name);
  }
  const m = gl.getProgramParameter(p, gl.ACTIVE_UNIFORMS);
  for (let i = 0; i < m; i++) {
    const u = gl.getActiveUniform(p, i);
    loc[u.name] = gl.getUniformLocation(p, u.name);
  }
  return { program: p, loc };
}

// --- scene graph ------------------------------------------------------------------
class Node3D {
  constructor(mesh = null) {
    this.mesh = mesh;
    this.local = M4.identity();
    this.children = [];
    this.visible = true;
  }

  add(child) {
    this.children.push(child);
    return child;
  }
}

class Scene3D {
  constructor(canvas, opts = {}) {
    this.canvas = canvas;
    const gl = canvas.getContext("webgl", { antialias: true, alpha: true, premultipliedAlpha: false });
    if (!gl) throw new Error("WebGL nicht verfügbar");
    this.gl = gl;
    this.mesh = compileProgram(gl, MESH_VS, MESH_FS);
    this.points = compileProgram(gl, POINT_VS, POINT_FS);
    this.flat = compileProgram(gl, FLAT_VS, FLAT_FS);
    this.root = new Node3D();
    this.clouds = [];
    this.flats = [];
    this.rim = opts.rim || [0.0, 0.32, 0.3];
    // the presenter stage is css-scaled, the canvas must render at the scaled size to stay sharp
    this.pixelScale = opts.pixelScale || (() => 1);
    this.camera = {
      target: opts.target || [0, 0, 0.1],
      yaw: opts.yaw ?? -0.7,
      pitch: opts.pitch ?? 0.45,
      dist: opts.dist ?? 0.9,
      minDist: opts.minDist ?? 0.25,
      maxDist: opts.maxDist ?? 6,
      fov: opts.fov ?? 0.75,
    };
    this.autoRotate = opts.autoRotate ?? 0.15;
    this.lastInteraction = -1e9;
    this.view = M4.identity();
    this.proj = M4.identity();
    this.eye = [0, 0, 0];
    this.width = 1;
    this.height = 1;
    this._bindControls();
  }

  _bindControls() {
    const c = this.canvas;
    let drag = null;
    c.addEventListener("pointerdown", (e) => {
      drag = { x: e.clientX, y: e.clientY, pan: e.button === 2 || e.shiftKey };
      c.setPointerCapture(e.pointerId);
      this.lastInteraction = performance.now();
    });
    c.addEventListener("pointermove", (e) => {
      if (!drag) return;
      const dx = e.clientX - drag.x, dy = e.clientY - drag.y;
      drag.x = e.clientX; drag.y = e.clientY;
      const cam = this.camera;
      if (drag.pan) {
        // grab the floor: right = (-sin yaw, cos yaw), forward = (-cos yaw, -sin yaw)
        const s = cam.dist * 0.0015;
        const cy = Math.cos(cam.yaw), sy = Math.sin(cam.yaw);
        cam.target[0] += (sy * dx - cy * dy) * s;
        cam.target[1] += (-cy * dx - sy * dy) * s;
      } else {
        cam.yaw -= dx * 0.008;
        cam.pitch = Math.max(-0.2, Math.min(1.45, cam.pitch + dy * 0.006));
      }
      this.lastInteraction = performance.now();
    });
    const end = () => { drag = null; };
    c.addEventListener("pointerup", end);
    c.addEventListener("pointercancel", end);
    c.addEventListener("contextmenu", (e) => e.preventDefault());
    c.addEventListener("wheel", (e) => {
      e.preventDefault();
      const cam = this.camera;
      cam.dist = Math.max(cam.minDist, Math.min(cam.maxDist, cam.dist * Math.exp(e.deltaY * 0.0012)));
      this.lastInteraction = performance.now();
    }, { passive: false });
  }

  // upload a geometry as a mesh
  createMesh(geometry) {
    const gl = this.gl;
    const buf = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, buf);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(geometry.data), gl.STATIC_DRAW);
    return { buf, count: geometry.data.length / 10 };
  }

  // a point cloud: positions xyz, colours rgba (0..1); returns a handle to update
  createCloud(opts = {}) {
    const cloud = {
      buf: this.gl.createBuffer(), count: 0, size: opts.size ?? 0.02, soft: opts.soft ?? 0,
      blend: opts.blend ?? false, visible: true, reveal: 1e6,
    };
    this.clouds.push(cloud);
    return cloud;
  }

  setCloud(cloud, positions, colors) {
    const n = positions.length / 3;
    const data = new Float32Array(n * 7);
    for (let i = 0; i < n; i++) {
      data[i * 7] = positions[i * 3];
      data[i * 7 + 1] = positions[i * 3 + 1];
      data[i * 7 + 2] = positions[i * 3 + 2];
      data[i * 7 + 3] = colors[i * 4];
      data[i * 7 + 4] = colors[i * 4 + 1];
      data[i * 7 + 5] = colors[i * 4 + 2];
      data[i * 7 + 6] = colors[i * 4 + 3];
    }
    const gl = this.gl;
    gl.bindBuffer(gl.ARRAY_BUFFER, cloud.buf);
    gl.bufferData(gl.ARRAY_BUFFER, data, gl.DYNAMIC_DRAW);
    cloud.count = n;
  }

  // unlit coloured primitives (lines or triangles) with alpha, e.g. floor rings
  createFlat(mode, vertices) {
    const gl = this.gl;
    const buf = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, buf);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(vertices), gl.STATIC_DRAW);
    const flat = { buf, count: vertices.length / 7, mode: mode === "lines" ? gl.LINES : gl.TRIANGLES, local: M4.identity(), visible: true };
    this.flats.push(flat);
    return flat;
  }

  resize() {
    const dpr = Math.min((window.devicePixelRatio || 1) * this.pixelScale(), 2.5);
    const w = Math.max(1, Math.round(this.canvas.clientWidth * dpr));
    const h = Math.max(1, Math.round(this.canvas.clientHeight * dpr));
    if (this.canvas.width !== w || this.canvas.height !== h) {
      this.canvas.width = w;
      this.canvas.height = h;
    }
    this.width = this.canvas.clientWidth;
    this.height = this.canvas.clientHeight;
    this.dpr = dpr;
  }

  _updateCamera(dt) {
    const cam = this.camera;
    if (this.autoRotate && performance.now() - this.lastInteraction > 4000) cam.yaw += this.autoRotate * dt;
    const cp = Math.cos(cam.pitch);
    this.eye = [
      cam.target[0] + cam.dist * cp * Math.cos(cam.yaw),
      cam.target[1] + cam.dist * cp * Math.sin(cam.yaw),
      cam.target[2] + cam.dist * Math.sin(cam.pitch),
    ];
    this.view = M4.lookAt(this.eye, cam.target, [0, 0, 1]);
    this.proj = M4.perspective(cam.fov, this.width / this.height, Math.max(0.01, cam.dist * 0.02), cam.dist * 30 + 20);
  }

  // world point to css pixels on the canvas; null behind the camera
  project(x, y, z) {
    const p = M4.apply(M4.multiply(this.proj, this.view), x, y, z);
    if (p[3] <= 0) return null;
    return { x: (p[0] / p[3] * 0.5 + 0.5) * this.width, y: (0.5 - p[1] / p[3] * 0.5) * this.height };
  }

  render(dt = 0.016) {
    this.resize();
    this._updateCamera(dt);
    const gl = this.gl;
    gl.viewport(0, 0, this.canvas.width, this.canvas.height);
    gl.clearColor(0, 0, 0, 0);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.enable(gl.DEPTH_TEST);
    gl.disable(gl.BLEND);

    // flats first without depth writes (floor glow, shadow), so the robot covers them
    if (this.flats.length) {
      const f = this.flat;
      gl.useProgram(f.program);
      gl.uniformMatrix4fv(f.loc.uProj, false, this.proj);
      gl.uniformMatrix4fv(f.loc.uView, false, this.view);
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      gl.depthMask(false);
      for (const flat of this.flats) {
        if (!flat.visible) continue;
        gl.uniformMatrix4fv(f.loc.uModel, false, flat.local);
        gl.bindBuffer(gl.ARRAY_BUFFER, flat.buf);
        gl.enableVertexAttribArray(f.loc.aPos);
        gl.vertexAttribPointer(f.loc.aPos, 3, gl.FLOAT, false, 28, 0);
        gl.enableVertexAttribArray(f.loc.aColor);
        gl.vertexAttribPointer(f.loc.aColor, 4, gl.FLOAT, false, 28, 12);
        gl.drawArrays(flat.mode, 0, flat.count);
      }
      gl.depthMask(true);
      gl.disable(gl.BLEND);
    }

    const m = this.mesh;
    gl.useProgram(m.program);
    gl.uniformMatrix4fv(m.loc.uProj, false, this.proj);
    gl.uniformMatrix4fv(m.loc.uView, false, this.view);
    gl.uniform3fv(m.loc.uEye, this.eye);
    gl.uniform3fv(m.loc.uRim, this.rim);
    const draw = (node, parent) => {
      if (!node.visible) return;
      const world = M4.multiply(parent, node.local);
      if (node.mesh) {
        gl.uniformMatrix4fv(m.loc.uModel, false, world);
        gl.bindBuffer(gl.ARRAY_BUFFER, node.mesh.buf);
        gl.enableVertexAttribArray(m.loc.aPos);
        gl.vertexAttribPointer(m.loc.aPos, 3, gl.FLOAT, false, 40, 0);
        gl.enableVertexAttribArray(m.loc.aNormal);
        gl.vertexAttribPointer(m.loc.aNormal, 3, gl.FLOAT, false, 40, 12);
        gl.enableVertexAttribArray(m.loc.aColor);
        gl.vertexAttribPointer(m.loc.aColor, 4, gl.FLOAT, false, 40, 24);
        gl.drawArrays(gl.TRIANGLES, 0, node.mesh.count);
      }
      for (const c of node.children) draw(c, world);
    };
    draw(this.root, M4.identity());
    gl.disableVertexAttribArray(m.loc.aNormal);

    if (this.clouds.length) {
      const p = this.points;
      gl.useProgram(p.program);
      gl.uniformMatrix4fv(p.loc.uProj, false, this.proj);
      gl.uniformMatrix4fv(p.loc.uView, false, this.view);
      // point size in pixels per metre at distance 1
      gl.uniform1f(p.loc.uScale, (this.canvas.height / 2) / Math.tan(this.camera.fov / 2));
      for (const cloud of this.clouds) {
        if (!cloud.visible || !cloud.count) continue;
        if (cloud.blend) {
          gl.enable(gl.BLEND);
          gl.blendFunc(gl.SRC_ALPHA, gl.ONE);
          gl.depthMask(false);
        }
        gl.uniform1f(p.loc.uSize, cloud.size);
        gl.uniform1f(p.loc.uSoft, cloud.soft);
        gl.uniform1f(p.loc.uReveal, cloud.reveal);
        gl.bindBuffer(gl.ARRAY_BUFFER, cloud.buf);
        gl.enableVertexAttribArray(p.loc.aPos);
        gl.vertexAttribPointer(p.loc.aPos, 3, gl.FLOAT, false, 28, 0);
        gl.enableVertexAttribArray(p.loc.aColor);
        gl.vertexAttribPointer(p.loc.aColor, 4, gl.FLOAT, false, 28, 12);
        gl.drawArrays(gl.POINTS, 0, cloud.count);
        if (cloud.blend) {
          gl.disable(gl.BLEND);
          gl.depthMask(true);
        }
      }
    }
  }
}

// --- floor: soft shadow, glowing rings ------------------------------------------
function addFloor(scene, radius = 0.5, color = [0.0, 0.76, 0.71]) {
  const v = [];
  const seg = 64;
  // shadow under the robot, dark in the middle, fading out
  for (let i = 0; i < seg; i++) {
    const a0 = (i / seg) * Math.PI * 2, a1 = ((i + 1) / seg) * Math.PI * 2;
    v.push(0, 0, 0.001, 0, 0, 0, 0.55);
    v.push(Math.cos(a0) * 0.24, Math.sin(a0) * 0.2, 0.001, 0, 0, 0, 0);
    v.push(Math.cos(a1) * 0.24, Math.sin(a1) * 0.2, 0.001, 0, 0, 0, 0);
  }
  const shadow = scene.createFlat("triangles", v);
  const l = [];
  const rings = [radius * 0.45, radius * 0.75, radius];
  rings.forEach((r, k) => {
    const alpha = 0.35 - k * 0.09;
    for (let i = 0; i < 96; i++) {
      const a0 = (i / 96) * Math.PI * 2, a1 = ((i + 1) / 96) * Math.PI * 2;
      l.push(Math.cos(a0) * r, Math.sin(a0) * r, 0, ...color, alpha);
      l.push(Math.cos(a1) * r, Math.sin(a1) * r, 0, ...color, alpha);
    }
  });
  // spokes every 30 degrees, like a radar
  for (let i = 0; i < 12; i++) {
    const a = (i / 12) * Math.PI * 2;
    l.push(Math.cos(a) * radius * 0.3, Math.sin(a) * radius * 0.3, 0, ...color, 0.12);
    l.push(Math.cos(a) * radius, Math.sin(a) * radius, 0, ...color, 0.02);
  }
  const rings3d = scene.createFlat("lines", l);
  return { shadow, rings: rings3d };
}

// --- the robot ----------------------------------------------------------------------
// dimensions roughly like the yahboom rosmaster x3 (metres)
const ROBOT_DIM = {
  wheelRadius: 0.04,
  wheelWidth: 0.036,
  wheelX: 0.085, // half the wheelbase
  wheelY: 0.105, // half the track
};

// colours taken from the photos of our x3: green pcb plates, black frame,
// brass standoffs, green mecanum rollers
const COLORS = {
  chassis: "#1c1e23",
  chassisDark: "#111317",
  plate: "#1f7a43",
  plateTop: "#238a4c",
  acrylic: "#0f1013",
  brass: "#c9a24e",
  silver: "#b9bec7",
  rubber: "#2e6b45",
  rubberDark: "#24563a",
  pcb: "#1f6a3e",
  hailo: "#2a4f8c",
  lidar: "#1a1c20",
  black: "#0e1013",
  white: "#e8eaee",
  accent: [0.0, 1.0, 0.725],
  red: [1.0, 0.18, 0.2],
};

function buildWheel(scene, handed) {
  const g = new Geometry();
  const r = ROBOT_DIM.wheelRadius;
  const w = ROBOT_DIM.wheelWidth;
  // black side plates and hub
  g.cylinder("y", 0, w / 2 - 0.003, 0, r * 0.8, 0.005, 18, COLORS.black, "#1a1c21");
  g.cylinder("y", 0, -w / 2 + 0.003, 0, r * 0.8, 0.005, 18, COLORS.black, "#1a1c21");
  g.cylinder("y", 0, 0, 0, r * 0.38, w * 0.9, 14, COLORS.black, "#22252b");
  g.cylinder("y", 0, w / 2 + 0.002, 0, r * 0.16, 0.004, 10, COLORS.silver);
  // green rollers at 45 degrees, the mecanum trick
  const n = 10;
  for (let i = 0; i < n; i++) {
    const a = (i / n) * Math.PI * 2;
    const dx = Math.cos(a), dz = Math.sin(a);
    const center = M4.translation(dx * r * 0.8, 0, dz * r * 0.8);
    const tilt = M4.rotation(dx, 0, dz, handed * Math.PI / 4);
    g.push(M4.multiply(center, tilt));
    g.cylinder("y", 0, 0, 0, r * 0.18, w * 1.05, 8, COLORS.rubber, COLORS.rubberDark);
    g.pop();
  }
  return new Node3D(scene.createMesh(g));
}

// thin tube through a list of points (cables, gooseneck)
function tube(g, points, radius, color) {
  for (let i = 0; i + 1 < points.length; i++) {
    const [ax, ay, az] = points[i], [bx, by, bz] = points[i + 1];
    const dx = bx - ax, dy = by - ay, dz = bz - az;
    const len = Math.hypot(dx, dy, dz);
    if (len < 1e-6) continue;
    // rotate the z axis onto the segment
    const angle = Math.acos(Math.max(-1, Math.min(1, dz / len)));
    const rot = Math.hypot(dx, dy) < 1e-9 ? M4.identity() : M4.rotation(-dy, dx, 0, angle);
    g.push(M4.multiply(M4.translation((ax + bx) / 2, (ay + by) / 2, (az + bz) / 2), rot));
    g.cylinder("z", 0, 0, 0, radius, len + radius, 6, color);
    g.pop();
  }
}

// flat ring in the local x-y plane, glowing; used for the sound waves
function ring(g, radius, width, color, glow = 1.0, segments = 40) {
  const ri = radius - width / 2, ro = radius + width / 2;
  for (let i = 0; i < segments; i++) {
    const a0 = (i / segments) * Math.PI * 2, a1 = ((i + 1) / segments) * Math.PI * 2;
    const c0 = Math.cos(a0), s0 = Math.sin(a0), c1 = Math.cos(a1), s1 = Math.sin(a1);
    g.quad([c0 * ri, s0 * ri, 0], [c0 * ro, s0 * ro, 0], [c1 * ro, s1 * ro, 0], [c1 * ri, s1 * ri, 0], color, glow);
  }
}

// builds the robot; returns the node plus handles for animation
// layout after the photos in media/bilder: three green plates, orbbec low at
// the front, pi with the white c270 mount at the front, lidar on two tiers of
// brass standoffs at the rear as the highest point, gooseneck mic on the right
function buildRobot(scene) {
  const root = new Node3D();
  const body = new Geometry();
  const R = ROBOT_DIM;

  // black chassis frame with the four motors
  body.box(0, 0, 0.07, 0.25, 0.13, 0.04, COLORS.chassis, 0, { top: "#262931" });
  for (const sx of [1, -1]) {
    for (const sy of [1, -1]) {
      body.cylinder("y", sx * R.wheelX, sy * 0.062, R.wheelRadius, 0.016, 0.04, 12, COLORS.black, COLORS.silver);
    }
  }
  // lipo pack under the chassis between the wheels
  body.box(-0.03, 0, 0.04, 0.1, 0.07, 0.034, "#15171b", 0, { top: "#1d2025" });
  body.box(-0.03, 0.0352, 0.042, 0.06, 0.0005, 0.016, "#f2d21b");
  // rear bracket with the white bar
  body.box(-0.128, 0, 0.07, 0.006, 0.1, 0.04, COLORS.plate);
  body.cylinder("y", -0.133, 0, 0.075, 0.006, 0.08, 10, COLORS.white);

  // lower green plate
  body.box(0, 0, 0.1, 0.27, 0.2, 0.004, COLORS.plate, 0, { top: COLORS.plateTop });
  body.box(0, 0.1005, 0.1, 0.25, 0.002, 0.003, COLORS.accent, 0.6);
  body.box(0, -0.1005, 0.1, 0.25, 0.002, 0.003, COLORS.accent, 0.6);
  // orbbec astra: long black bar low at the front, on the lower plate
  body.box(0.115, 0, 0.122, 0.03, 0.13, 0.038, "#121418", 0, { front: "#0b0c0f" });
  for (const sy of [0.065, -0.065]) body.cylinder("x", 0.115, sy, 0.122, 0.019, 0.03, 18, "#121418", "#0b0c0f");
  body.cylinder("x", 0.1305, 0.05, 0.124, 0.007, 0.002, 14, "#050506", [0.55, 0.15, 0.2], 0.5);
  body.cylinder("x", 0.1305, 0.012, 0.124, 0.006, 0.002, 14, "#050506", [0.2, 0.4, 0.9], 0.6);
  body.cylinder("x", 0.1305, -0.045, 0.124, 0.007, 0.002, 14, "#050506", "#1a1c22");
  // cable bundle between the plates
  body.box(-0.03, 0, 0.13, 0.15, 0.13, 0.05, "#101114");
  // brass standoffs to the middle plate
  for (const sx of [0.085, -0.115]) {
    for (const sy of [0.075, -0.075]) body.cylinder("z", sx, sy, 0.13, 0.004, 0.06, 8, COLORS.brass);
  }

  // middle green plate, set back from the front
  body.box(-0.02, 0, 0.162, 0.23, 0.17, 0.004, COLORS.plate, 0, { top: COLORS.plateTop });
  body.box(-0.02, 0.0855, 0.162, 0.21, 0.002, 0.003, COLORS.accent, 0.6);
  body.box(-0.02, -0.0855, 0.162, 0.21, 0.002, 0.003, COLORS.accent, 0.6);
  // raspberry pi 5 with cooler and the hailo hat, at the front
  body.box(0.045, 0, 0.168, 0.085, 0.056, 0.003, COLORS.pcb);
  body.box(0.045, 0, 0.176, 0.04, 0.04, 0.012, COLORS.black);
  body.box(0.045, 0, 0.19, 0.065, 0.056, 0.003, COLORS.hailo);
  body.box(0.045, 0.012, 0.1935, 0.022, 0.022, 0.004, "#101216");
  body.box(0.08, -0.024, 0.176, 0.016, 0.014, 0.012, COLORS.silver);
  body.box(0.08, 0.004, 0.176, 0.016, 0.014, 0.012, COLORS.silver);
  // white 3d printed mount with the tilt servo on top of the pi
  body.box(0.045, 0, 0.222, 0.05, 0.056, 0.06, COLORS.white, 0, { top: "#f4f5f7" });
  body.box(0.071, 0.012, 0.24, 0.004, 0.022, 0.03, "#15171b");

  // round black speaker in the middle
  body.cylinder("y", -0.012, 0.03, 0.207, 0.034, 0.04, 26, "#17191d", "#22252b");
  for (let i = 0; i < 3; i++) body.cylinder("y", -0.012, 0.0505 + i * 0.0001, 0.207, 0.028 - i * 0.008, 0.0005, 22, "#2c3037");

  // rear tower: expansion board, black acrylic plate, then the lidar
  for (const sx of [-0.045, -0.135]) {
    for (const sy of [0.04, -0.04]) {
      body.cylinder("z", sx, sy, 0.209, 0.004, 0.09, 8, COLORS.brass);
      body.cylinder("z", sx, sy, 0.292, 0.004, 0.072, 8, COLORS.brass);
    }
  }
  body.box(-0.09, 0, 0.176, 0.09, 0.075, 0.003, "#1a1d22");
  body.box(-0.08, 0.015, 0.186, 0.03, 0.03, 0.016, "#2a2e35");
  body.box(-0.115, -0.02, 0.18, 0.016, 0.016, 0.008, COLORS.black);
  body.box(-0.06, -0.03, 0.18, 0.004, 0.004, 0.003, [0.8, 0.3, 1.0], 1.0);
  body.box(-0.12, 0.03, 0.18, 0.004, 0.004, 0.003, [0.3, 0.5, 1.0], 1.0);
  body.box(-0.09, 0, 0.255, 0.11, 0.1, 0.004, COLORS.acrylic, 0, { top: "#17181c" });
  body.box(-0.08, 0.01, 0.259, 0.03, 0.016, 0.003, COLORS.pcb);
  body.box(-0.07, 0.01, 0.261, 0.003, 0.003, 0.002, [0.3, 1, 0.4], 1.0);

  // gooseneck microphone on the right side toward the rear
  tube(body, [[-0.06, -0.05, 0.2], [-0.07, -0.085, 0.22], [-0.075, -0.11, 0.25], [-0.068, -0.125, 0.285]], 0.004, "#16181c");
  body.cylinder("z", -0.068, -0.125, 0.315, 0.0085, 0.06, 16, "#121417", "#1e2126");
  body.cylinder("z", -0.068, -0.125, 0.292, 0.0095, 0.004, 16, [0.3, 0.4, 1.0], [0.3, 0.4, 1.0], 0.9);
  // ball head as stacked discs, with the grille slits
  [[0.009, 0.343], [0.0125, 0.349], [0.0135, 0.357], [0.0125, 0.365], [0.009, 0.371]].forEach(([r, z]) => {
    body.cylinder("z", -0.068, -0.125, z, r, 0.0065, 16, "#1b1d21", "#24272c");
  });
  // xt60 lead on the right
  tube(body, [[-0.02, -0.07, 0.12], [-0.03, -0.12, 0.14], [-0.05, -0.15, 0.17]], 0.0025, "#c42a2a");
  body.box(-0.05, -0.152, 0.175, 0.012, 0.016, 0.012, "#e6b82a");

  const bodyNode = root.add(new Node3D(scene.createMesh(body)));
  bodyNode.local = M4.identity();

  // logitech c270 on top of the white mount, tilts with the servo
  const camGeo = new Geometry();
  camGeo.box(0.004, 0, 0.006, 0.024, 0.05, 0.03, "#3a3e45", 0, { front: "#22252a" });
  for (const sy of [0.025, -0.025]) camGeo.cylinder("x", 0.004, sy, 0.006, 0.015, 0.024, 18, "#3a3e45", "#22252a");
  camGeo.cylinder("x", 0.0165, -0.012, 0.006, 0.0085, 0.002, 16, "#050506", [0.2, 0.3, 0.6], 0.6);
  camGeo.box(0.0165, -0.026, 0.006, 0.001, 0.003, 0.003, [0.2, 1, 0.4], 1.0);
  // clip that holds it on the mount
  camGeo.box(-0.012, 0, -0.008, 0.012, 0.03, 0.022, "#22252a");
  const camTilt = root.add(new Node3D(scene.createMesh(camGeo)));

  // rplidar a1: base plate with the motor below, spinning head on top
  const lidarBase = new Geometry();
  lidarBase.box(-0.09, 0, 0.331, 0.11, 0.075, 0.006, COLORS.lidar);
  lidarBase.cylinder("z", -0.06, -0.025, 0.312, 0.014, 0.03, 16, COLORS.silver, "#8f949c");
  lidarBase.cylinder("z", -0.09, 0, 0.337, 0.036, 0.006, 28, "#2a2e35");
  root.add(new Node3D(scene.createMesh(lidarBase)));
  const head = new Geometry();
  head.cylinder("z", 0, 0, 0, 0.037, 0.038, 36, "#17191d", "#22252b");
  head.cylinder("z", 0, 0, -0.012, 0.0378, 0.003, 36, "#2a2e35");
  head.cylinder("z", 0, 0, 0.0192, 0.02, 0.001, 28, "#24272d");
  head.box(0.036, 0.012, 0.004, 0.004, 0.012, 0.012, COLORS.red, 1.2);
  head.box(0.036, -0.014, 0.004, 0.004, 0.012, 0.012, "#050506");
  const lidarHead = root.add(new Node3D(scene.createMesh(head)));
  const lidarPos = M4.translation(-0.09, 0, 0.359);

  // sound waves for the hardware slide: out of the speaker, into the microphone
  const waveGeo = new Geometry();
  ring(waveGeo, 1, 0.06, COLORS.accent, 1.0);
  const waveMesh = scene.createMesh(waveGeo);
  const speakerWaves = [0, 1, 2].map(() => root.add(new Node3D(waveMesh)));
  const micWaves = [0, 1, 2].map(() => root.add(new Node3D(waveMesh)));
  [...speakerWaves, ...micWaves].forEach((n) => { n.visible = false; });

  // wheels: front left, front right, rear left, rear right
  const wheels = [];
  const spots = [[1, 1, 1], [1, -1, -1], [-1, 1, -1], [-1, -1, 1]];
  for (const [sx, sy, handed] of spots) {
    const node = root.add(buildWheel(scene, handed));
    wheels.push({ node, x: sx * R.wheelX, y: sy * R.wheelY, angle: 0 });
  }

  const state = { lidarAngle: 0, tilt: 0, tiltTarget: 0, wave: 0 };
  const effects = { speaker: false, mic: false };

  // advance animation by dt seconds for the robot velocity (vx, vy, omega)
  function animate(dt, vx = 0, vy = 0, omega = 0, lidarSpin = 5.5, tiltDeg = null) {
    const k = R.wheelX + R.wheelY;
    const speeds = [vx - vy - k * omega, vx + vy + k * omega, vx + vy - k * omega, vx - vy + k * omega];
    wheels.forEach((w, i) => {
      w.angle += (speeds[i] / R.wheelRadius) * dt;
      w.node.local = M4.multiply(M4.translation(w.x, w.y, R.wheelRadius), M4.rotation(0, 1, 0, w.angle));
    });
    state.lidarAngle += lidarSpin * Math.PI * 2 * dt;
    lidarHead.local = M4.multiply(lidarPos, M4.rotation(0, 0, 1, state.lidarAngle));
    if (tiltDeg != null) state.tiltTarget = (tiltDeg * Math.PI) / 180;
    state.tilt += (state.tiltTarget - state.tilt) * Math.min(1, dt * 4);
    camTilt.local = M4.multiply(M4.translation(0.06, 0, 0.268), M4.rotation(0, 1, 0, -state.tilt));
    state.wave += dt * 0.8;
    speakerWaves.forEach((n, k) => {
      n.visible = effects.speaker;
      if (!n.visible) return;
      // rings leave the speaker face to the left and grow
      const p = (state.wave + k / 3) % 1, s = 0.03 + p * 0.045;
      n.local = M4.multiply(M4.translation(-0.012, 0.055 + p * 0.07, 0.207), M4.multiply(M4.rotation(1, 0, 0, Math.PI / 2), M4.scaling(s, s, s)));
    });
    micWaves.forEach((n, k) => {
      n.visible = effects.mic;
      if (!n.visible) return;
      // rings close in on the microphone head
      const p = (state.wave + k / 3) % 1, s = 0.075 - p * 0.058;
      n.local = M4.multiply(M4.translation(-0.068, -0.125, 0.357), M4.scaling(s, s, s));
    });
  }
  animate(0);

  // anchor points for labels on the hardware slide
  const anchors = {
    lidar: [-0.09, 0, 0.38],
    depth: [0.13, 0.04, 0.13],
    camera: [0.07, -0.03, 0.285],
    pi: [0.06, 0.03, 0.19],
    wheel: [0.085, 0.125, 0.06],
    battery: [-0.03, -0.04, 0.045],
    speaker: [-0.012, 0.05, 0.215],
    mic: [-0.068, -0.125, 0.36],
  };

  // highlight a part on the hardware slide: "speaker" or "mic"
  function setEffect(name, on) {
    if (name in effects) effects[name] = !!on;
  }

  return { node: root, animate, anchors, setEffect };
}

// flat arrow on the floor pointing along +x, length 1, scaled by the caller
function buildArrow(scene, color = [0.0, 1.0, 0.725]) {
  const g = new Geometry();
  g.quad([0, -0.012, 0.004], [0.78, -0.012, 0.004], [0.78, 0.012, 0.004], [0, 0.012, 0.004], color, 0.9);
  g.tri([0.78, -0.05, 0.004], [1, 0, 0.004], [0.78, 0.05, 0.004], color, 0.9);
  const node = new Node3D(scene.createMesh(g));
  node.visible = false;
  return node;
}

window.Robot3D = { M4, Geometry, Node3D, Scene3D, buildRobot, buildArrow, addFloor, hexColor };
