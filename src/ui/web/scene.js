'use strict';
// True 3D perspective + orthographic WebGL RViz renderer for Pure Nav.
// Supports point clouds, live scans, M-Detector dynamic points, lit 3D voxels,
// terrain surfaces, ESDF slices, dynamic obstacle cylinders, 3D robot footprint,
// adaptive ground grid, and 3D trajectories — zero external dependencies.

const MapCameraMath = (() => {
  const DEG = Math.PI / 180;

  function mat4Mul(a, b) {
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

  function mat4Perspective(fovRad, aspect, near, far) {
    const f = 1 / Math.tan(fovRad / 2);
    const nf = 1 / (near - far);
    const out = new Float32Array(16);
    out[0] = f / Math.max(aspect, 1e-4);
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
    if (len < 1e-6) { xx = 1; xy = 0; xz = 0; } else { xx /= len; xy /= len; xz /= len; }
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

  function mat4Invert(m) {
    const out = new Float32Array(16);
    const a00 = m[0], a01 = m[1], a02 = m[2], a03 = m[3];
    const a10 = m[4], a11 = m[5], a12 = m[6], a13 = m[7];
    const a20 = m[8], a21 = m[9], a22 = m[10], a23 = m[11];
    const a30 = m[12], a31 = m[13], a32 = m[14], a33 = m[15];
    const b00 = a00 * a11 - a01 * a10, b01 = a00 * a12 - a02 * a10;
    const b02 = a00 * a13 - a03 * a10, b03 = a01 * a12 - a02 * a11;
    const b04 = a01 * a13 - a03 * a11, b05 = a02 * a13 - a03 * a12;
    const b06 = a20 * a31 - a21 * a30, b07 = a20 * a32 - a22 * a30;
    const b08 = a20 * a33 - a23 * a30, b09 = a21 * a32 - a22 * a31;
    const b10 = a21 * a33 - a23 * a31, b11 = a22 * a33 - a23 * a32;
    let det = b00 * b11 - b01 * b10 + b02 * b09 + b03 * b08 - b04 * b07 + b05 * b06;
    if (Math.abs(det) < 1e-12) return null;
    det = 1 / det;
    out[0]  = (a11 * b11 - a12 * b10 + a13 * b09) * det;
    out[1]  = (a02 * b10 - a01 * b11 - a03 * b09) * det;
    out[2]  = (a31 * b05 - a32 * b04 + a33 * b03) * det;
    out[3]  = (a22 * b04 - a21 * b05 - a23 * b03) * det;
    out[4]  = (a12 * b08 - a10 * b11 - a13 * b07) * det;
    out[5]  = (a00 * b11 - a02 * b08 + a03 * b07) * det;
    out[6]  = (a32 * b02 - a30 * b05 - a33 * b01) * det;
    out[7]  = (a20 * b05 - a22 * b02 + a23 * b01) * det;
    out[8]  = (a10 * b10 - a11 * b08 + a13 * b06) * det;
    out[9]  = (a01 * b08 - a00 * b10 - a03 * b06) * det;
    out[10] = (a30 * b04 - a31 * b02 + a33 * b00) * det;
    out[11] = (a21 * b02 - a20 * b04 - a23 * b00) * det;
    out[12] = (a11 * b07 - a10 * b09 - a12 * b06) * det;
    out[13] = (a00 * b09 - a01 * b07 + a02 * b06) * det;
    out[14] = (a31 * b01 - a30 * b03 - a32 * b00) * det;
    out[15] = (a20 * b03 - a21 * b01 + a22 * b00) * det;
    return out;
  }

  function buildCamera(params) {
    const width = Math.max(1, params.width || 1);
    const height = Math.max(1, params.height || 1);
    const zoom = Math.max(0.01, params.zoom || 30);
    const center = params.center || [0, 0, 0];
    const cz = Number.isFinite(center[2]) ? center[2] : 0;
    const target = [center[0], center[1], cz];
    const top = Boolean(params.top);
    const fovDeg = params.fovDeg || 48;
    const fovRad = fovDeg * DEG;

    let proj, view, eye;
    if (top) {
      const halfW = width / (2 * zoom);
      const halfH = height / (2 * zoom);
      eye = [target[0], target[1], target[2] + 200];
      proj = mat4Ortho(-halfW, halfW, -halfH, halfH, 0.1, 1000);
      view = mat4LookAt(eye, target, [0, 1, 0]);
    } else {
      const az = Number.isFinite(params.azimuth) ? params.azimuth : -0.6;
      const el = Math.max(4 * DEG, Math.min(89 * DEG, Number.isFinite(params.elevation) ? params.elevation : 45 * DEG));
      // Match perceived scale at target plane between 2D zoom and 3D perspective.
      const dist = Math.max(0.8, Math.min(450, (height / (2 * zoom)) / Math.tan(fovRad / 2)));
      const cosEl = Math.cos(el);
      eye = [
        target[0] + dist * cosEl * Math.sin(az),
        target[1] - dist * cosEl * Math.cos(az),
        target[2] + dist * Math.sin(el),
      ];
      proj = mat4Perspective(fovRad, width / height, 0.05, 800);
      view = mat4LookAt(eye, target, [0, 0, 1]);
    }
    const mvp = mat4Mul(proj, view);
    const invMvp = mat4Invert(mvp);
    return { width, height, target, eye, proj, view, mvp, invMvp, top };
  }

  function projectToScreen(cam, p) {
    const m = cam.mvp;
    const x = p[0], y = p[1], z = p[2] || 0;
    const cx = m[0] * x + m[4] * y + m[8]  * z + m[12];
    const cy = m[1] * x + m[5] * y + m[9]  * z + m[13];
    const cz = m[2] * x + m[6] * y + m[10] * z + m[14];
    const cw = m[3] * x + m[7] * y + m[11] * z + m[15];
    if (cw <= 1e-5) return [NaN, NaN, NaN, false];
    const nx = cx / cw, ny = cy / cw, nz = cz / cw;
    return [
      (nx * 0.5 + 0.5) * cam.width,
      (0.5 - ny * 0.5) * cam.height,
      nz,
      nz >= -1.05 && nz <= 1.05,
    ];
  }

  function unprojectToGround(cam, sx, sy, groundZ = 0) {
    if (!cam.invMvp) return null;
    const nx = (sx / cam.width) * 2 - 1;
    const ny = 1 - (sy / cam.height) * 2;
    const m = cam.invMvp;
    const unproj = nz => {
      const x = m[0] * nx + m[4] * ny + m[8]  * nz + m[12];
      const y = m[1] * nx + m[5] * ny + m[9]  * nz + m[13];
      const z = m[2] * nx + m[6] * ny + m[10] * nz + m[14];
      const w = m[3] * nx + m[7] * ny + m[11] * nz + m[15];
      return Math.abs(w) > 1e-7 ? [x / w, y / w, z / w] : null;
    };
    const p0 = unproj(-1);
    const p1 = unproj(1);
    if (!p0 || !p1) return null;
    const dz = p1[2] - p0[2];
    if (Math.abs(dz) < 1e-7) return [p0[0], p0[1], groundZ];
    const t = (groundZ - p0[2]) / dz;
    if (!cam.top && t < 0) return null;
    return [p0[0] + t * (p1[0] - p0[0]), p0[1] + t * (p1[1] - p0[1]), groundZ];
  }

  return { buildCamera, projectToScreen, unprojectToGround };
})();

class MapScene {
  constructor(canvas) {
    const gl = this.gl = canvas.getContext('webgl', { alpha: true, antialias: true, depth: true });
    if (!gl) throw new Error('WebGL unavailable');
    this.canvas = canvas;
    this.lost = false;
    this.buffers = new Map();

    const compile = (type, src) => {
      const s = gl.createShader(type);
      gl.shaderSource(s, src);
      gl.compileShader(s);
      if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(s));
      return s;
    };
    const link = (vs, fs) => {
      const p = gl.createProgram();
      gl.attachShader(p, compile(gl.VERTEX_SHADER, vs));
      gl.attachShader(p, compile(gl.FRAGMENT_SHADER, fs));
      gl.linkProgram(p);
      if (!gl.getProgramParameter(p, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(p));
      return p;
    };

    // 1. Point cloud / scan / M-Detector / occupancy voxel program
    this.pointProgram = link(`
      attribute vec3 position;
      attribute vec3 normal;
      uniform mat4 mvp;
      uniform float pointSize;
      varying float altitude;
      varying float shade;
      void main() {
        gl_Position = mvp * vec4(position, 1.0);
        gl_PointSize = pointSize;
        altitude = position.z;
        vec3 keyDir = normalize(vec3(0.45, 0.35, 0.82));
        vec3 fillDir = normalize(vec3(-0.6, -0.4, 0.5));
        float key = max(0.0, dot(normal, keyDir));
        float fill = max(0.0, dot(normal, fillDir));
        shade = 0.38 + 0.50 * key + 0.16 * fill;
      }`, `
      precision mediump float;
      varying float altitude;
      varying float shade;
      uniform float roundPoint, layerKind, colorMode, opacity;
      vec3 turboRamp(float t) {
        vec3 c0 = vec3(0.18, 0.45, 0.92);
        vec3 c1 = vec3(0.10, 0.80, 0.78);
        vec3 c2 = vec3(0.48, 0.90, 0.38);
        vec3 c3 = vec3(0.98, 0.76, 0.22);
        vec3 c4 = vec3(0.95, 0.32, 0.30);
        if (t < 0.25) return mix(c0, c1, t * 4.0);
        if (t < 0.50) return mix(c1, c2, (t - 0.25) * 4.0);
        if (t < 0.75) return mix(c2, c3, (t - 0.50) * 4.0);
        return mix(c3, c4, (t - 0.75) * 4.0);
      }
      vec3 viridisRamp(float t) {
        vec3 c0 = vec3(0.27, 0.01, 0.33);
        vec3 c1 = vec3(0.19, 0.41, 0.55);
        vec3 c2 = vec3(0.13, 0.66, 0.52);
        vec3 c3 = vec3(0.74, 0.87, 0.15);
        if (t < 0.33) return mix(c0, c1, t * 3.0);
        if (t < 0.66) return mix(c1, c2, (t - 0.33) * 3.0);
        return mix(c2, c3, (t - 0.66) * 3.0);
      }
      void main() {
        float edge = 1.0;
        if (roundPoint > 0.5) {
          float d = distance(gl_PointCoord, vec2(0.5));
          if (d > 0.5) discard;
          edge = 1.0 - smoothstep(0.32, 0.5, d);
        }
        float h = clamp(altitude * 0.32 + 0.22, 0.0, 1.0);
        vec3 color;
        if (layerKind > 1.5) {
          // M-Detector moving foreground points: vivid coral-magenta glow
          color = vec3(1.0, 0.28, 0.56);
        } else if (layerKind > 0.5) {
          // PointCloud Map
          if (colorMode > 1.5) color = vec3(0.42, 0.72, 0.96);
          else if (colorMode > 0.5) color = viridisRamp(h);
          else color = turboRamp(h);
        } else if (layerKind < -0.5) {
          // Live LiDAR scan
          color = vec3(0.35, 0.96, 1.0);
        } else {
          // Shaded 3D Occupancy Voxels
          vec3 base = mix(vec3(0.30, 0.44, 0.68), vec3(0.56, 0.66, 0.95), h);
          color = base * shade;
        }
        gl_FragColor = vec4(color, opacity * edge);
      }`);

    // 2. Colored 3D geometry program (grid, axes, terrain, ESDF, obstacles, robot, paths)
    this.colorProgram = link(`
      attribute vec3 position;
      attribute vec4 color;
      uniform mat4 mvp;
      void main() {
        gl_Position = mvp * vec4(position, 1.0);
        vColor = color;
      }`.replace('void main()', 'varying vec4 vColor;\nvoid main()'), `
      precision mediump float;
      varying vec4 vColor;
      uniform float opacity;
      void main() {
        gl_FragColor = vec4(vColor.rgb, vColor.a * opacity);
      }`);

    this.pPosLoc = gl.getAttribLocation(this.pointProgram, 'position');
    this.pNormLoc = gl.getAttribLocation(this.pointProgram, 'normal');
    this.cPosLoc = gl.getAttribLocation(this.colorProgram, 'position');
    this.cColLoc = gl.getAttribLocation(this.colorProgram, 'color');
    this.dynPosBuf = gl.createBuffer();
    this.dynColBuf = gl.createBuffer();

    canvas.addEventListener('webglcontextlost', e => { e.preventDefault(); this.lost = true; });
    canvas.addEventListener('webglcontextrestored', () => location.reload());
  }

  draw(layers, camera, extras = {}) {
    const gl = this.gl;
    if (this.lost) return false;
    const dpr = camera.dpr || 1;
    const pw = Math.max(1, Math.round(camera.width * dpr));
    const ph = Math.max(1, Math.round(camera.height * dpr));
    if (this.canvas.width !== pw || this.canvas.height !== ph) {
      this.canvas.width = pw;
      this.canvas.height = ph;
    }
    gl.viewport(0, 0, pw, ph);
    gl.clearColor(0, 0, 0, 0);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);

    const cam = camera.built || MapCameraMath.buildCamera(camera);

    const used = new Set(layers.map(layer => layer.bufferKey));
    for (const [key, entry] of this.buffers) {
      if (!used.has(key)) {
        gl.deleteBuffer(entry.posBuffer);
        gl.deleteBuffer(entry.normBuffer);
        this.buffers.delete(key);
      }
    }

    gl.enable(gl.DEPTH_TEST);
    gl.depthFunc(gl.LEQUAL);
    gl.enable(gl.BLEND);
    gl.blendFuncSeparate(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA, gl.ONE, gl.ONE_MINUS_SRC_ALPHA);

    // Pass A: Ground Grid + World Origin Axes
    if (extras.showGrid) {
      this._drawGridAndAxes(cam, extras.gridStep || 1, extras.groundZ || 0, camera.center);
    }

    // Pass B: Terrain Surface & ESDF in 3D WebGL (no 2D canvas depth fight)
    if (extras.surfaceLayer) {
      this._drawSurfaceLayer(cam, extras.surfaceLayer.layer, extras.surfaceLayer.alpha);
    }
    if (extras.esdfLayer) {
      this._drawEsdfLayer(cam, extras.esdfLayer.layer, extras.esdfLayer.alpha);
    }

    // Pass C: Point clouds, Live Scans, M-Detector Points, Shaded 3D Occupancy Voxels
    if (layers.length) {
      gl.useProgram(this.pointProgram);
      gl.enableVertexAttribArray(this.pPosLoc);
      gl.enableVertexAttribArray(this.pNormLoc);
      gl.uniformMatrix4fv(gl.getUniformLocation(this.pointProgram, 'mvp'), false, cam.mvp);
      const colorMode = camera.colorMode === 'viridis' ? 1 : camera.colorMode === 'flat' ? 2 : 0;
      gl.uniform1f(gl.getUniformLocation(this.pointProgram, 'colorMode'), colorMode);
      const ordered = [
        ...layers.filter(layer => layer.alpha === 1),
        ...layers.filter(layer => layer.alpha < 1),
      ];
      for (const { id, layer, alpha, bufferKey } of ordered) {
        const voxel = id === 'occupancy' && layer.resolution_m > 0;
        const entry = this.bindLayer(bufferKey, layer, voxel);
        if (!entry.count) continue;
        gl.bindBuffer(gl.ARRAY_BUFFER, entry.posBuffer);
        gl.vertexAttribPointer(this.pPosLoc, 3, gl.FLOAT, false, 0, 0);
        gl.bindBuffer(gl.ARRAY_BUFFER, entry.normBuffer);
        gl.vertexAttribPointer(this.pNormLoc, 3, gl.FLOAT, false, 0, 0);
        const kind = id === 'mdetector' ? 2 : id === 'points' ? 1 : id === 'scan' ? -1 : 0;
        const pSize = (camera.pointSize || 3) * dpr * (id === 'mdetector' ? 1.65 : id === 'scan' ? 1.15 : 1.0);
        gl.uniform1f(gl.getUniformLocation(this.pointProgram, 'pointSize'), pSize);
        gl.uniform1f(gl.getUniformLocation(this.pointProgram, 'roundPoint'), voxel ? 0 : 1);
        gl.uniform1f(gl.getUniformLocation(this.pointProgram, 'layerKind'), kind);
        gl.uniform1f(gl.getUniformLocation(this.pointProgram, 'opacity'), alpha);
        gl.depthMask(alpha === 1);
        gl.drawArrays(voxel ? gl.TRIANGLES : gl.POINTS, 0, entry.count);
      }
      gl.depthMask(true);
    }

    // Pass D: 3D Dynamic Obstacle Cylinders & 3D Robot Chassis Footprint
    if (extras.obstacles?.length) {
      this._drawDynamicObstacles(cam, extras.obstacles);
    }
    if (extras.robotBox) {
      this._drawRobotBox(cam, extras.robotBox);
    }

    return true;
  }

  _drawColorPrimitives(cam, mode, verts, cols, opacity = 1, depthWrite = true) {
    if (!verts.length) return;
    const gl = this.gl;
    gl.useProgram(this.colorProgram);
    gl.uniformMatrix4fv(gl.getUniformLocation(this.colorProgram, 'mvp'), false, cam.mvp);
    gl.uniform1f(gl.getUniformLocation(this.colorProgram, 'opacity'), opacity);
    gl.enableVertexAttribArray(this.cPosLoc);
    gl.enableVertexAttribArray(this.cColLoc);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.dynPosBuf);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(verts), gl.STREAM_DRAW);
    gl.vertexAttribPointer(this.cPosLoc, 3, gl.FLOAT, false, 0, 0);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.dynColBuf);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(cols), gl.STREAM_DRAW);
    gl.vertexAttribPointer(this.cColLoc, 4, gl.FLOAT, false, 0, 0);
    gl.depthMask(depthWrite);
    gl.drawArrays(mode, 0, verts.length / 3);
    gl.depthMask(true);
  }

  _drawGridAndAxes(cam, step, groundZ, center) {
    const gl = this.gl;
    const verts = [], cols = [];
    const span = Math.max(20, step * 24);
    const cx = Math.round((center[0] || 0) / step) * step;
    const cy = Math.round((center[1] || 0) / step) * step;
    const majorStep = step * 5;
    const pushLine = (a, b, rgba) => {
      verts.push(a[0], a[1], a[2], b[0], b[1], b[2]);
      cols.push(...rgba, ...rgba);
    };
    for (let x = cx - span; x <= cx + span + 1e-6; x += step) {
      const isOrigin = Math.abs(x) < step * 0.01;
      const isMajor = Math.abs(Math.round(x / majorStep) * majorStep - x) < step * 0.05;
      const rgba = isOrigin ? [0.28, 0.36, 0.48, 0.85]
        : isMajor ? [0.22, 0.27, 0.35, 0.62] : [0.16, 0.20, 0.26, 0.38];
      pushLine([x, cy - span, groundZ - 0.004], [x, cy + span, groundZ - 0.004], rgba);
    }
    for (let y = cy - span; y <= cy + span + 1e-6; y += step) {
      const isOrigin = Math.abs(y) < step * 0.01;
      const isMajor = Math.abs(Math.round(y / majorStep) * majorStep - y) < step * 0.05;
      const rgba = isOrigin ? [0.28, 0.36, 0.48, 0.85]
        : isMajor ? [0.22, 0.27, 0.35, 0.62] : [0.16, 0.20, 0.26, 0.38];
      pushLine([cx - span, y, groundZ - 0.004], [cx + span, y, groundZ - 0.004], rgba);
    }
    // RViz world origin triad (X red, Y green, Z blue)
    const axisLen = Math.max(1.2, step * 1.5);
    pushLine([0, 0, groundZ], [axisLen, 0, groundZ], [0.96, 0.30, 0.32, 0.95]);
    pushLine([0, 0, groundZ], [0, axisLen, groundZ], [0.20, 0.84, 0.48, 0.95]);
    pushLine([0, 0, groundZ], [0, 0, groundZ + axisLen], [0.28, 0.58, 0.98, 0.95]);
    this._drawColorPrimitives(cam, gl.LINES, verts, cols, 1, false);
  }

  _drawSurfaceLayer(cam, layer, alpha) {
    if (!layer?.points?.length) return;
    const palette = [
      [0.16, 0.20, 0.26], [0.22, 0.72, 0.48], [0.92, 0.78, 0.32],
      [0.95, 0.56, 0.26], [0.94, 0.32, 0.42], [0.89, 0.22, 0.34],
      [0.32, 0.86, 0.85], [0.65, 0.47, 0.82], [0.52, 0.58, 0.66],
    ];
    const h = Math.max(0.03, (layer.resolution_m || 0.2) * 0.48);
    const verts = [], cols = [];
    for (let i = 0; i < layer.points.length; i++) {
      const p = layer.points[i];
      if (!Array.isArray(p) || p.length !== 3 || !p.every(Number.isFinite)) continue;
      const c = palette[layer.types?.[i]] || palette[0];
      const [x, y, z] = p;
      verts.push(
        x - h, y - h, z,  x + h, y - h, z,  x + h, y + h, z,
        x - h, y - h, z,  x + h, y + h, z,  x - h, y + h, z
      );
      for (let k = 0; k < 6; k++) cols.push(c[0], c[1], c[2], 0.44);
    }
    this._drawColorPrimitives(cam, this.gl.TRIANGLES, verts, cols, alpha, false);
  }

  _drawEsdfLayer(cam, layer, alpha) {
    if (!layer?.points?.length) return;
    const h = Math.max(0.04, (layer.resolution_m || 0.16) * 0.42);
    const verts = [], cols = [];
    for (let i = 0; i < layer.points.length; i++) {
      const p = layer.points[i];
      const d = layer.distances_m?.[i];
      if (!Array.isArray(p) || p.length !== 3 || !p.every(Number.isFinite) || !Number.isFinite(d)) continue;
      const t = Math.max(0, Math.min(1, d / 2.0));
      // Red (danger close) -> Amber -> Cyan -> Blue (far safe)
      const r = t < 0.5 ? 0.96 : 0.96 - (t - 0.5) * 1.4;
      const g = t < 0.5 ? 0.25 + t * 1.2 : 0.85 - (t - 0.5) * 0.4;
      const b = t < 0.5 ? 0.20 : 0.20 + (t - 0.5) * 1.5;
      const [x, y, z] = p;
      verts.push(
        x - h, y - h, z,  x + h, y - h, z,  x + h, y + h, z,
        x - h, y - h, z,  x + h, y + h, z,  x - h, y + h, z
      );
      for (let k = 0; k < 6; k++) cols.push(r, g, b, 0.55);
    }
    this._drawColorPrimitives(cam, this.gl.TRIANGLES, verts, cols, alpha, false);
  }

  _drawDynamicObstacles(cam, obstacles) {
    const gl = this.gl;
    const verts = [], cols = [];
    const lineVerts = [], lineCols = [];
    const segs = 16;
    for (const obs of obstacles) {
      if (!Array.isArray(obs.position) || obs.position.length < 3 || !obs.position.every(Number.isFinite)) continue;
      const [ox, oy, oz] = obs.position;
      const r = Math.max(0.15, Number.isFinite(obs.radius_m) ? obs.radius_m : 0.35);
      const h = 0.72;
      const z0 = oz - 0.1, z1 = oz + h;
      const isMdet = obs.source === 'm_detector' || obs.source === 'hybrid';
      const fillCol = isMdet ? [1.0, 0.26, 0.54, 0.36] : [0.98, 0.42, 0.22, 0.34];
      const wireCol = isMdet ? [1.0, 0.42, 0.68, 0.95] : [1.0, 0.58, 0.30, 0.95];
      for (let i = 0; i < segs; i++) {
        const a0 = (i / segs) * Math.PI * 2;
        const a1 = ((i + 1) / segs) * Math.PI * 2;
        const x0 = ox + r * Math.cos(a0), y0 = oy + r * Math.sin(a0);
        const x1 = ox + r * Math.cos(a1), y1 = oy + r * Math.sin(a1);
        verts.push(x0, y0, z0, x1, y1, z0, x1, y1, z1, x0, y0, z0, x1, y1, z1, x0, y0, z1);
        for (let k = 0; k < 6; k++) cols.push(...fillCol);
        lineVerts.push(x0, y0, z1, x1, y1, z1, x0, y0, z0, x1, y1, z0);
        lineCols.push(...wireCol, ...wireCol, ...wireCol, ...wireCol);
      }
      if (Array.isArray(obs.velocity) && obs.velocity.length >= 2 && obs.velocity.every(Number.isFinite)) {
        const vx = obs.velocity[0], vy = obs.velocity[1], vz = obs.velocity[2] || 0;
        const speed = Math.hypot(vx, vy);
        if (speed > 0.05) {
          const horizon = 1.2;
          const tx = ox + vx * horizon, ty = oy + vy * horizon, tz = oz + 0.35 + vz * horizon;
          lineVerts.push(ox, oy, oz + 0.35, tx, ty, tz);
          lineCols.push(1, 0.85, 0.25, 1, 1, 0.35, 0.20, 1);
        }
      }
    }
    this._drawColorPrimitives(cam, gl.TRIANGLES, verts, cols, 1, false);
    this._drawColorPrimitives(cam, gl.LINES, lineVerts, lineCols, 1, false);
  }

  _drawRobotBox(cam, box) {
    const gl = this.gl;
    const { position: p, orientation: q, length_m = 0.62, width_m = 0.62, height_m = 0.45, tracking = true } = box;
    if (!Array.isArray(p) || p.length < 3 || !Array.isArray(q) || q.length !== 4) return;
    const [qx, qy, qz, qw] = q;
    const r00 = 1 - 2 * (qy * qy + qz * qz), r01 = 2 * (qx * qy - qw * qz), r02 = 2 * (qx * qz + qw * qy);
    const r10 = 2 * (qx * qy + qw * qz), r11 = 1 - 2 * (qx * qx + qz * qz), r12 = 2 * (qy * qz - qw * qx);
    const r20 = 2 * (qx * qz - qw * qy), r21 = 2 * (qy * qz + qw * qx), r22 = 1 - 2 * (qx * qx + qy * qy);
    const xf = (lx, ly, lz) => [
      p[0] + r00 * lx + r01 * ly + r02 * lz,
      p[1] + r10 * lx + r11 * ly + r12 * lz,
      p[2] + r20 * lx + r21 * ly + r22 * lz,
    ];
    const hx = length_m / 2, hy = width_m / 2, hz = height_m;
    const c = [
      xf(-hx, -hy, 0), xf(hx, -hy, 0), xf(hx, hy, 0), xf(-hx, hy, 0),
      xf(-hx, -hy, hz), xf(hx, -hy, hz), xf(hx, hy, hz), xf(-hx, hy, hz),
    ];
    const edges = [[0,1],[1,2],[2,3],[3,0],[4,5],[5,6],[6,7],[7,4],[0,4],[1,5],[2,6],[3,7]];
    const edgeCol = tracking ? [0.22, 0.95, 0.78, 0.95] : [0.98, 0.65, 0.16, 0.95];
    const fillCol = tracking ? [0.16, 0.78, 0.68, 0.20] : [0.95, 0.58, 0.14, 0.22];
    const lVerts = [], lCols = [], tVerts = [], tCols = [];
    for (const [a, b] of edges) {
      lVerts.push(...c[a], ...c[b]);
      lCols.push(...edgeCol, ...edgeCol);
    }
    // Heading arrow on chassis top
    const nose = xf(hx + 0.28, 0, hz * 0.55);
    const wingL = xf(hx - 0.04, hy * 0.45, hz * 0.55);
    const wingR = xf(hx - 0.04, -hy * 0.45, hz * 0.55);
    const tail = xf(-hx * 0.35, 0, hz * 0.55);
    lVerts.push(...tail, ...nose, ...nose, ...wingL, ...nose, ...wingR);
    for (let i = 0; i < 6; i++) lCols.push(0.45, 0.98, 0.88, 1);
    const quads = [[0,1,2,3],[4,5,6,7],[0,1,5,4],[1,2,6,5],[2,3,7,6],[3,0,4,7]];
    for (const [i0, i1, i2, i3] of quads) {
      tVerts.push(...c[i0], ...c[i1], ...c[i2], ...c[i0], ...c[i2], ...c[i3]);
      for (let k = 0; k < 6; k++) tCols.push(...fillCol);
    }
    this._drawColorPrimitives(cam, gl.TRIANGLES, tVerts, tCols, 1, false);
    this._drawColorPrimitives(cam, gl.LINES, lVerts, lCols, 1, false);
  }

  bindLayer(id, layer, voxel) {
    const gl = this.gl;
    if (!this.buffers.has(id)) {
      this.buffers.set(id, {
        posBuffer: gl.createBuffer(),
        normBuffer: gl.createBuffer(),
      });
    }
    const entry = this.buffers.get(id);
    const key = layer.sequence === undefined ? layer :
      `${layer.session}/${layer.frame}/${layer.sequence}/${layer.stamp_ns}/${layer.resolution_m}/${layer.points.length}`;
    if (entry.key === key) return entry;

    const vertices = [];
    const normals = [];
    const faces = [
      [[0, 1, 3, 0, 3, 2], [0, 0, -1]],
      [[4, 6, 7, 4, 7, 5], [0, 0, 1]],
      [[0, 4, 5, 0, 5, 1], [0, -1, 0]],
      [[2, 3, 7, 2, 7, 6], [0, 1, 0]],
      [[0, 2, 6, 0, 6, 4], [-1, 0, 0]],
      [[1, 5, 7, 1, 7, 3], [1, 0, 0]],
    ];
    const half = (layer.resolution_m || 0) / 2;
    for (const p of layer.points) {
      if (!Array.isArray(p) || p.length !== 3 || !p.every(Number.isFinite)) continue;
      if (voxel) {
        for (const [indices, n] of faces) {
          for (const k of indices) {
            vertices.push(
              p[0] + (k & 1 ? half : -half),
              p[1] + (k & 2 ? half : -half),
              p[2] + (k & 4 ? half : -half)
            );
            normals.push(n[0], n[1], n[2]);
          }
        }
      } else {
        vertices.push(p[0], p[1], p[2]);
        normals.push(0, 0, 1);
      }
    }
    gl.bindBuffer(gl.ARRAY_BUFFER, entry.posBuffer);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(vertices), gl.DYNAMIC_DRAW);
    gl.bindBuffer(gl.ARRAY_BUFFER, entry.normBuffer);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(normals), gl.DYNAMIC_DRAW);
    entry.count = vertices.length / 3;
    entry.key = key;
    return entry;
  }
}

if (typeof window !== 'undefined') {
  window.MapCameraMath = MapCameraMath;
  window.MapScene = MapScene;
}
