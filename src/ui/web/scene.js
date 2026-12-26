'use strict';
// RViz-grade WebGL renderer for point clouds, live scans, and shaded 3D occupancy voxels.
class MapScene {
  constructor(canvas) {
    const gl = this.gl = canvas.getContext('webgl', {alpha: true, antialias: true});
    if (!gl) throw new Error('WebGL unavailable');
    this.canvas = canvas;
    this.lost = false;
    const shader = (type, source) => {
      const s = gl.createShader(type);
      gl.shaderSource(s, source);
      gl.compileShader(s);
      if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(s));
      return s;
    };
    const program = this.program = gl.createProgram();
    gl.attachShader(program, shader(gl.VERTEX_SHADER, `
      attribute vec3 position;
      attribute vec3 normal;
      uniform vec3 center;
      uniform vec2 viewport;
      uniform float zoom, azimuth, elevation, pointSize, top;
      varying float altitude;
      varying float shade;
      void main() {
        vec3 p = position - center;
        float side = sin(azimuth) * p.x + cos(azimuth) * p.y;
        vec3 q = vec3(
          cos(azimuth) * p.x - sin(azimuth) * p.y,
          sin(elevation) * side + cos(elevation) * p.z,
          -cos(elevation) * side + sin(elevation) * p.z
        );
        q = mix(q, p, top);
        gl_Position = vec4(q.xy * zoom * 2.0 / viewport, -q.z / 100000.0, 1.0);
        gl_PointSize = pointSize;
        altitude = position.z;
        // Directional studio lighting for crisp 3D voxel depth.
        vec3 lightDir = normalize(vec3(0.45, 0.35, 0.82));
        shade = 0.52 + 0.48 * max(0.0, dot(normal, lightDir));
      }`));
    gl.attachShader(program, shader(gl.FRAGMENT_SHADER, `
      precision mediump float;
      varying float altitude;
      varying float shade;
      uniform float roundPoint, pointCloud, opacity;
      vec3 heightColor(float t) {
        // RViz-inspired AxisColor/Turbo ramp: cyan -> emerald -> amber -> coral.
        vec3 c0 = vec3(0.16, 0.52, 0.88);
        vec3 c1 = vec3(0.14, 0.82, 0.72);
        vec3 c2 = vec3(0.56, 0.90, 0.36);
        vec3 c3 = vec3(0.98, 0.78, 0.24);
        vec3 c4 = vec3(0.95, 0.36, 0.32);
        if (t < 0.25) return mix(c0, c1, t * 4.0);
        if (t < 0.50) return mix(c1, c2, (t - 0.25) * 4.0);
        if (t < 0.75) return mix(c2, c3, (t - 0.50) * 4.0);
        return mix(c3, c4, (t - 0.75) * 4.0);
      }
      void main() {
        float edge = 1.0;
        if (roundPoint > 0.5) {
          float d = distance(gl_PointCoord, vec2(0.5));
          if (d > 0.5) discard;
          edge = 1.0 - smoothstep(0.36, 0.5, d);
        }
        float h = clamp(altitude * 0.28 + 0.25, 0.0, 1.0);
        vec3 color;
        if (pointCloud > 0.5) {
          color = heightColor(h);
        } else if (pointCloud < -0.5) {
          // Crisp cyan-white for real-time LiDAR scan returns.
          color = vec3(0.45, 0.96, 1.0);
        } else {
          // Lit slate-indigo occupancy voxels modulated by height.
          vec3 base = mix(vec3(0.36, 0.48, 0.68), vec3(0.58, 0.66, 0.92), h);
          color = base * shade;
        }
        gl_FragColor = vec4(color, opacity * edge);
      }`));
    gl.linkProgram(program);
    if (!gl.getProgramParameter(program, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(program));
    this.buffers = new Map();
    this.posLoc = gl.getAttribLocation(program, 'position');
    this.normLoc = gl.getAttribLocation(program, 'normal');
    canvas.addEventListener('webglcontextlost', e => { e.preventDefault(); this.lost = true; });
    canvas.addEventListener('webglcontextrestored', () => location.reload());
  }

  draw(layers, camera) {
    const gl = this.gl;
    if (this.lost) return false;
    const {width, height, dpr, center, zoom, azimuth, elevation, top, pointSize} = camera;
    if (this.canvas.width !== width * dpr || this.canvas.height !== height * dpr) {
      this.canvas.width = width * dpr;
      this.canvas.height = height * dpr;
    }
    gl.viewport(0, 0, this.canvas.width, this.canvas.height);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    const used = new Set(layers.map(layer => layer.bufferKey));
    for (const [key, entry] of this.buffers) {
      if (!used.has(key)) {
        gl.deleteBuffer(entry.posBuffer);
        gl.deleteBuffer(entry.normBuffer);
        this.buffers.delete(key);
      }
    }
    if (!layers.length) return true;
    gl.useProgram(this.program);
    gl.enableVertexAttribArray(this.posLoc);
    gl.enableVertexAttribArray(this.normLoc);
    const u = name => gl.getUniformLocation(this.program, name);
    gl.uniform3fv(u('center'), center);
    gl.uniform2f(u('viewport'), width, height);
    for (const [name, value] of Object.entries({
      zoom, azimuth, elevation, top: top ? 1 : 0, pointSize: pointSize * dpr,
    })) gl.uniform1f(u(name), value);
    gl.enable(gl.DEPTH_TEST);
    gl.enable(gl.BLEND);
    gl.blendFuncSeparate(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA, gl.ONE, gl.ONE_MINUS_SRC_ALPHA);
    // Opaque current pass writes depth; transparent history blends cleanly over it.
    const ordered = [
      ...layers.filter(layer => layer.alpha === 1),
      ...layers.filter(layer => layer.alpha < 1),
    ];
    for (const {id, layer, alpha, bufferKey} of ordered) {
      const voxel = id === 'occupancy' && layer.resolution_m > 0;
      const entry = this.bindLayer(bufferKey, layer, voxel);
      gl.bindBuffer(gl.ARRAY_BUFFER, entry.posBuffer);
      gl.vertexAttribPointer(this.posLoc, 3, gl.FLOAT, false, 0, 0);
      gl.bindBuffer(gl.ARRAY_BUFFER, entry.normBuffer);
      gl.vertexAttribPointer(this.normLoc, 3, gl.FLOAT, false, 0, 0);
      gl.uniform1f(u('roundPoint'), voxel ? 0 : 1);
      gl.uniform1f(u('pointCloud'), id === 'points' ? 1 : id === 'scan' ? -1 : 0);
      gl.uniform1f(u('opacity'), alpha);
      gl.depthMask(alpha === 1);
      gl.drawArrays(voxel ? gl.TRIANGLES : gl.POINTS, 0, entry.count);
    }
    gl.depthMask(true);
    return true;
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
    const half = layer.resolution_m / 2;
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
