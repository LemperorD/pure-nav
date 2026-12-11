'use strict';
// 点云与体素共享深度缓冲，两张 Canvas 使用相同的正交投影。
class MapScene {
  constructor(canvas) {
    this.canvas = canvas;
    const gl = this.gl = canvas.getContext('webgl', {alpha: true, antialias: true});
    if (!gl) throw new Error('WebGL unavailable');
    const shader = (type, source) => {
      const s = gl.createShader(type); gl.shaderSource(s, source); gl.compileShader(s);
      if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(s));
      return s;
    };
    const program = this.program = gl.createProgram();
    gl.attachShader(program, shader(gl.VERTEX_SHADER, `
      attribute vec3 position; uniform vec3 center; uniform vec2 viewport;
      uniform float zoom, azimuth, elevation, pointSize, top;
      varying float altitude;
      void main() {
        vec3 p = position - center;
        float side = sin(azimuth)*p.x + cos(azimuth)*p.y;
        vec3 q = vec3(cos(azimuth)*p.x-sin(azimuth)*p.y,
          sin(elevation)*side+cos(elevation)*p.z,
          -cos(elevation)*side+sin(elevation)*p.z);
        q = mix(q, p, top);
        gl_Position = vec4(q.xy * zoom * 2.0 / viewport, -q.z / 100000.0, 1.0);
        gl_PointSize = pointSize; altitude = position.z;
      }`));
    gl.attachShader(program, shader(gl.FRAGMENT_SHADER, `
      precision mediump float; varying float altitude; uniform float roundPoint, pointCloud, opacity;
      void main() {
        if (roundPoint > .5 && distance(gl_PointCoord, vec2(.5)) > .5) discard;
        float h = clamp(altitude * .12 + .35, 0.0, 1.0);
        vec3 color = pointCloud > .5 ? mix(vec3(.20,.72,.82), vec3(1.0,.89,.53), h)
          : pointCloud < -.5 ? vec3(.51,.92,.94) : vec3(.50,.66,.80);
        gl_FragColor = vec4(color, opacity);
      }`));
    gl.linkProgram(program);
    if (!gl.getProgramParameter(program, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(program));
    this.buffers = new Map();
    canvas.addEventListener('webglcontextlost', e => { e.preventDefault(); this.lost = true; });
    canvas.addEventListener('webglcontextrestored', () => location.reload());
  }
  draw(layers, camera) {
    const gl = this.gl;
    if (this.lost) return false;
    const {width, height, dpr, center, zoom, azimuth, elevation, top, pointSize} = camera;
    if (this.canvas.width !== width*dpr || this.canvas.height !== height*dpr) {
      this.canvas.width = width*dpr; this.canvas.height = height*dpr;
    }
    gl.viewport(0,0,this.canvas.width,this.canvas.height);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    const used = new Set(layers.map(layer => layer.bufferKey));
    for (const [key, entry] of this.buffers) {
      if (!used.has(key)) { gl.deleteBuffer(entry.buffer); this.buffers.delete(key); }
    }
    if (!layers.length) return true;
    gl.useProgram(this.program);
    const attr = gl.getAttribLocation(this.program,'position');
    gl.enableVertexAttribArray(attr);
    const u = name => gl.getUniformLocation(this.program,name);
    gl.uniform3fv(u('center'),center); gl.uniform2f(u('viewport'),width,height);
    for (const [name,value] of Object.entries({zoom,azimuth,elevation,top:top?1:0,
      pointSize:pointSize*dpr})) gl.uniform1f(u(name),value);
    gl.enable(gl.DEPTH_TEST);
    gl.enable(gl.BLEND);
    gl.blendFuncSeparate(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA, gl.ONE, gl.ONE_MINUS_SRC_ALPHA);
    // Current geometry keeps its normal depth ordering. History blends only
    // where it is visible through the current view and does not write depth.
    const ordered = [...layers.filter(layer => layer.alpha === 1), ...layers.filter(layer => layer.alpha < 1)];
    for (const {id, layer, alpha, bufferKey} of ordered) {
      const voxel = id === 'occupancy' && layer.resolution_m > 0;
      const entry = this.bindLayer(bufferKey, layer, voxel);
      gl.vertexAttribPointer(attr,3,gl.FLOAT,false,0,0);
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
    if (!this.buffers.has(id)) this.buffers.set(id, {buffer: gl.createBuffer()});
    const entry = this.buffers.get(id);
    gl.bindBuffer(gl.ARRAY_BUFFER, entry.buffer);
    const key = layer.sequence === undefined ? layer :
      `${layer.session}/${layer.frame}/${layer.sequence}/${layer.stamp_ns}/${layer.resolution_m}/${layer.points.length}`;
    if (entry.key === key) return entry;

    const vertices = [];
    const faces = [[0,1,3,0,3,2],[4,6,7,4,7,5],[0,4,5,0,5,1],
      [2,3,7,2,7,6],[0,2,6,0,6,4],[1,5,7,1,7,3]];
    const half = layer.resolution_m / 2;
    for (const p of layer.points) {
      if (!Array.isArray(p) || p.length !== 3 || !p.every(Number.isFinite)) continue;
      if (voxel) {
        for (const face of faces) for (const k of face)
          vertices.push(p[0]+(k&1?half:-half),p[1]+(k&2?half:-half),p[2]+(k&4?half:-half));
      } else vertices.push(...p);
    }
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(vertices), gl.DYNAMIC_DRAW);
    entry.count = vertices.length / 3;
    entry.key = key;
    return entry;
  }
}
