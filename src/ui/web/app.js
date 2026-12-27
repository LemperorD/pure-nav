'use strict';
const $ = id => document.getElementById(id);
const canvas = $('map'), ctx = canvas.getContext('2d');
const mapCanvas = $('mapLayers'), mapCtx = mapCanvas.getContext('2d');
const gizmoCanvas = $('gizmo'), gizmoCtx = gizmoCanvas?.getContext?.('2d') || null;
let scene = null;
try { if (typeof MapScene === 'function') scene = new MapScene($('scene')); } catch { /* Canvas fallback */ }

let actualHz = 0, rateCount = 0, rateStart = performance.now(), lastPublished = null;
let drawPending = false;
function draw() {
  if (drawPending) return;
  if (typeof requestAnimationFrame !== 'function') { render(); return; }
  drawPending = true;
  requestAnimationFrame(() => { drawPending = false; render(); });
}

const frames = ['未知', 'Map', 'Odom', 'Base', 'Lidar', 'Camera', 'Gimbal', 'IMU'];
const states = ['初始化', '正常跟踪', '定位退化', '定位丢失'];
const plans = ['未就绪', '可用', '已到达', '不可达', '不安全'];
let data = null, paused = false, follow = false, measuring = false;
let center = [0, 0], zoom = 30, width = 0, height = 0, hasFit = false;
let history = [], identity = '', lastSequence = '', marks = [], drag = null;
let pickingGoal = false, selectedGoal = null, goalIdentity = '', pendingTask = '', azimuth = -0.6;
let receivedAt = 0, networkError = '等待导航数据';
let activeCamera = null;
let logFilter = 'ALL', serverLogs = [], lastLogFetch = 0, logFilePath = '';

const finite = p => Array.isArray(p) && p.length >= 3 && p.every(Number.isFinite);
const is3d = () => $('view')?.value === '3d';
const groundZ = () => (finite(data?.state?.position) ? data.state.position[2] : 0);

function currentCamera() {
  const elev = Number($('elevation')?.value || 42) * Math.PI / 180;
  const params = {
    width: Math.max(1, width),
    height: Math.max(1, height),
    zoom,
    center: [center[0], center[1], groundZ()],
    azimuth,
    elevation: elev,
    top: !is3d(),
  };
  if (typeof MapCameraMath !== 'undefined') {
    activeCamera = MapCameraMath.buildCamera(params);
    return activeCamera;
  }
  activeCamera = null;
  return null;
}

function project(p) {
  const x = p[0] - center[0], y = p[1] - center[1];
  const z = (p[2] || 0) - groundZ();
  if (!is3d()) return [x, y, z];
  const angle = Number($('elevation')?.value || 42) * Math.PI / 180;
  const side = Math.sin(azimuth) * x + Math.cos(azimuth) * y;
  return [
    Math.cos(azimuth) * x - Math.sin(azimuth) * y,
    Math.sin(angle) * side + Math.cos(angle) * z,
    -Math.cos(angle) * side + Math.sin(angle) * z,
  ];
}

function screen(p) {
  if (activeCamera && typeof MapCameraMath !== 'undefined') {
    const [sx, sy] = MapCameraMath.projectToScreen(activeCamera, [p[0], p[1], p[2] || 0]);
    if (Number.isFinite(sx) && Number.isFinite(sy)) return [sx, sy];
    return [-99999, -99999];
  }
  const q = project(p);
  return [width / 2 + q[0] * zoom, height / 2 - q[1] * zoom];
}

function world(sx, sy) {
  const cam = activeCamera || currentCamera();
  if (cam && typeof MapCameraMath !== 'undefined') {
    const hit = MapCameraMath.unprojectToGround(cam, sx, sy, groundZ());
    if (hit && Number.isFinite(hit[0]) && Number.isFinite(hit[1])) return [hit[0], hit[1]];
  }
  return [center[0] + (sx - width / 2) / zoom, center[1] - (sy - height / 2) / zoom];
}

let priorMap = null, priorImage = null;
const frameNames = ['map', 'odom', 'base_footprint', 'chassis', 'gimbal', 'gimbal_yaw', 'gimbal_pitch', 'lidar', 'imu', 'camera'];
const frameVisible = new Set(frameNames);
const liveLayers = [
  ['surface', 'surface'],
  ['esdf', 'esdf'],
  ['occupancy', 'occupancy'],
  ['points', 'map'],
  ['scan', 'scan'],
  ['mdetector', 'm_detector_points'],
];
const cloudLayer = id => id === 'points' || id === 'scan' || id === 'mdetector';
const terrainColors = ['#283343', '#58b883', '#e9c75b', '#f1944c', '#f15972', '#e33f5c', '#53dfdc', '#a577cc', '#8594a8'];
const layerHistory = new Map();
const maxLayerFrames = 8;
const historyPointLimit = 5000;
let pausedAt = 0;

const matchesFrame = layer => layer && data && (layer.frame === undefined || layer.frame === data.state.frame);
const decayMs = () => Number($('mapDecay')?.value) || 0;
const layerVersion = layer => layer.sequence === undefined ? layer
  : `${layer.session}/${layer.frame}/${layer.sequence}/${layer.stamp_ns}`;

function archiveLayer(layer) {
  const stride = Math.ceil(layer.points.length / historyPointLimit);
  if (stride <= 1) return layer;
  const sampled = { ...layer, points: [] };
  for (const key of ['types', 'distances_m']) {
    if (layer[key]) sampled[key] = [];
  }
  for (let i = 0; i < layer.points.length; i += stride) {
    sampled.points.push(layer.points[i]);
    for (const key of ['types', 'distances_m']) {
      if (sampled[key]) sampled[key].push(layer[key][i]);
    }
  }
  return sampled;
}

function recordMapLayers(now) {
  const decay = decayMs();
  for (const [id, key] of liveLayers) {
    const layer = data[key];
    if (!decay || !matchesFrame(layer) || !layer?.points?.length) {
      layerHistory.delete(id);
      continue;
    }
    let entries = layerHistory.get(id) || [];
    const last = entries.at(-1), version = layerVersion(layer);
    if (!last || last.layer.session !== layer.session) entries = [];
    else if (last.version === version) continue;
    else {
      last.until = now;
      last.layer = archiveLayer(last.layer);
    }
    entries = entries.filter(entry => now - entry.until < decay).slice(-(maxLayerFrames - 1));
    entries.push({ layer, version, until: Infinity });
    layerHistory.set(id, entries);
  }
}

function selectedMapLayers() {
  const now = paused ? pausedAt : performance.now();
  const decay = decayMs();
  return liveLayers.flatMap(([id, key]) => {
    const layer = data?.[key];
    const toggle = $(id);
    if ((toggle && !toggle.checked) || !matchesFrame(layer) || !layer?.points?.length) return [];
    const current = { id, layer, alpha: 1, bufferKey: id };
    if (!decay) return [current];
    const entries = (layerHistory.get(id) || []).filter(entry => now - entry.until < decay);
    layerHistory.set(id, entries);
    const older = entries.slice(0, -1).map(entry => ({
      id, layer: entry.layer,
      alpha: 0.55 * Math.max(0, 1 - (now - entry.until) / decay),
      bufferKey: entry,
    }));
    return [...older, current];
  });
}

const priorVisible = () => Boolean($('prior')?.checked) && priorImage && matchesFrame(priorMap);
function priorPoint(x, y) {
  const [ox, oy, a] = priorMap.origin, r = priorMap.resolution_m;
  return [ox + r * (Math.cos(a) * x - Math.sin(a) * y), oy + r * (Math.sin(a) * x + Math.cos(a) * y), 0];
}
function drawPrior() {
  const a = screen(priorPoint(0, priorMap.height));
  const b = screen(priorPoint(priorMap.width, priorMap.height));
  const c = screen(priorPoint(0, 0));
  if (![...a, ...b, ...c].every(Number.isFinite)) return;
  mapCtx.save(); mapCtx.globalAlpha = 0.44;
  mapCtx.transform(
    (b[0] - a[0]) / priorMap.width, (b[1] - a[1]) / priorMap.width,
    (c[0] - a[0]) / priorMap.height, (c[1] - a[1]) / priorMap.height, a[0], a[1]);
  mapCtx.drawImage(priorImage, 0, 0, priorMap.width, priorMap.height);
  mapCtx.restore();
}

function drawFrame(frame) {
  if (!frameVisible.has(frame.name) || !finite(frame.position)) return;
  const q = frame.orientation;
  if (!Array.isArray(q) || q.length !== 4 || !q.every(Number.isFinite)) return;
  const [x, y, z, w] = q, p = frame.position;
  const axes = [
    [1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)],
    [2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)],
    [2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)],
  ];
  axes.forEach((axis, i) => line([p, p.map((v, k) => v + axis[k] * 0.45)], ['#f16e6e', '#67df96', '#6a9fff'][i], 2));
  const pixel = screen(p);
  if (pixel[0] > -50 && pixel[0] < width + 50 && pixel[1] > -50 && pixel[1] < height + 50) {
    ctx.font = '11px ui-monospace, SFMono-Regular, Menlo, monospace';
    ctx.fillStyle = '#dce8fa';
    ctx.fillText(frame.name, pixel[0] + 6, pixel[1] - 6);
  }
}

function availableFrames() {
  const result = [...(data?.frames || [])];
  const root = frames[data?.state.frame]?.toLowerCase();
  if (root && !result.some(f => f.name === root)) result.push({ name: root, position: [0, 0, 0], orientation: [0, 0, 0, 1] });
  if (!result.some(f => f.name === 'chassis') && data?.state.tracked_frame === 3) {
    result.push({ name: 'chassis', position: data.state.position, orientation: data.state.orientation });
  }
  return result;
}

async function loadPrior() {
  try {
    const response = await fetch('/api/prior-map');
    const value = await response.json();
    if (!response.ok || value.unavailable) { if ($('priorStatus')) $('priorStatus').textContent = '未配置'; return; }
    const decoded = new Image(); decoded.src = value.data_url; await decoded.decode();
    priorMap = value; priorImage = decoded;
    if ($('priorStatus')) $('priorStatus').title = `${value.name} · 仅作参考，规划使用实时地形`;
    if (!hasFit) fit();
    draw();
  } catch { if ($('priorStatus')) $('priorStatus').textContent = '读取失败'; }
}

function drawVoxel(p, size) {
  const h = size / 2;
  const corners = [];
  for (let z = -1; z <= 1; z += 2) for (let y = -1; y <= 1; y += 2) for (let x = -1; x <= 1; x += 2) {
    corners.push([p[0] + h * x, p[1] + h * y, p[2] + h * z]);
  }
  const faces = [[0,1,3,2],[4,6,7,5],[0,4,5,1],[2,3,7,6],[0,2,6,4],[1,5,7,3]];
  const sorted = faces.map((face, i) => ({ face, i, depth: face.reduce((n, k) => n + project(corners[k])[2], 0) })).sort((a, b) => a.depth - b.depth);
  for (const { face, i } of sorted) {
    mapCtx.fillStyle = ['#486b8c', '#91b6d7', '#5a83a8', '#6a97bd', '#527a9b', '#79a5c9'][i];
    mapCtx.beginPath();
    face.forEach((k, j) => { const [x, y] = screen(corners[k]); if (!j) mapCtx.moveTo(x, y); else mapCtx.lineTo(x, y); });
    mapCtx.closePath(); mapCtx.fill();
  }
}

function drawMapLayer(id, layer, view3d, pointSize, alpha) {
  const samples = [];
  for (const [index, point] of layer.points.entries()) {
    if (!finite(point)) continue;
    const [sx, sy] = screen(point);
    const depth = project(point)[2];
    if (sx < -50 || sx > width + 50 || sy < -50 || sy > height + 50) continue;
    samples.push({ index, point, depth, sx, sy });
  }
  if (view3d) samples.sort((a, b) => a.depth - b.depth);
  const cellSize = (layer.resolution_m || 0.2) * zoom;
  mapCtx.save();
  mapCtx.globalAlpha = alpha * (id === 'surface' ? 0.45 : 0.85);
  mapCtx.fillStyle = '#7fa8cd';
  for (const { index, point, sx, sy } of samples) {
    if (id === 'occupancy' && view3d && layer.resolution_m > 0) {
      drawVoxel(point, layer.resolution_m);
      continue;
    }
    if (id === 'surface') mapCtx.fillStyle = terrainColors[layer.types?.[index]] || terrainColors[0];
    if (id === 'esdf') {
      const distance = layer.distances_m?.[index];
      if (!Number.isFinite(distance)) continue;
      mapCtx.fillStyle = `hsl(${Math.min(1, Math.max(0, distance) / 2) * 220} 75% 55%)`;
    }
    if (id === 'points') {
      const level = Math.max(0, Math.min(1, point[2] * 0.12 + 0.35));
      mapCtx.fillStyle = `hsl(${190 - 141 * level} 65% ${51 + 24 * level}%)`;
    }
    if (id === 'scan') mapCtx.fillStyle = '#83ebf0';
    if (id === 'mdetector') mapCtx.fillStyle = '#ff478c';
    const size = cloudLayer(id) ? pointSize : Math.max(2, cellSize * (id === 'esdf' ? 0.45 : 1));
    mapCtx.fillRect(sx - size / 2, sy - size / 2, size, size);
  }
  mapCtx.restore();
}

const heading = q => Array.isArray(q) && q.length === 4 && q.every(Number.isFinite)
  ? Math.atan2(2 * (q[3] * q[2] + q[0] * q[1]), 1 - 2 * (q[1] ** 2 + q[2] ** 2)) : 0;

function routeValid(route) {
  try {
    return data.state.status === 1 && route.status === 1 && route.frame === data.state.frame
      && BigInt(route.stamp_ns) <= BigInt(data.state.stamp_ns)
      && BigInt(route.valid_until_ns) >= BigInt(data.state.stamp_ns);
  } catch { return false; }
}

function line(points, color, size = 2, dashed = false) {
  ctx.save();
  ctx.strokeStyle = color; ctx.lineWidth = size;
  if (dashed && typeof ctx.setLineDash === 'function') ctx.setLineDash([6, 4]);
  ctx.beginPath();
  let started = false;
  for (const p of points) {
    if (!finite(p)) { started = false; continue; }
    const [x, y] = screen(p);
    if (!Number.isFinite(x) || x < -5000 || x > width + 5000) { started = false; continue; }
    if (!started) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    started = true;
  }
  ctx.stroke();
  ctx.restore();
}

function drawObstacleOverlays(obstacles) {
  if (!obstacles?.length) return;
  ctx.save();
  ctx.font = '11px ui-monospace, SFMono-Regular, Menlo, monospace';
  for (const obs of obstacles) {
    if (!finite(obs.position)) continue;
    const p = obs.position;
    const r = Number.isFinite(obs.radius_m) ? obs.radius_m : 0.35;
    const [sx, sy] = screen([p[0], p[1], p[2] + 0.78]);
    const [bx, by] = screen(p);
    if (!Number.isFinite(bx) || bx < -100 || bx > width + 100) continue;
    if (!scene) {
      // Canvas fallback ring when WebGL isn't active
      ctx.strokeStyle = '#fb923c'; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.arc(bx, by, Math.max(6, r * zoom), 0, Math.PI * 2); ctx.stroke();
    }
    const vx = obs.velocity?.[0] || 0, vy = obs.velocity?.[1] || 0;
    const spd = Math.hypot(vx, vy);
    if (spd > 0.05) {
      const tip = [p[0] + vx * 1.2, p[1] + vy * 1.2, p[2] + 0.35];
      line([[p[0], p[1], p[2] + 0.35], tip], '#fbbf24', 2.2);
    }
    const label = `#${obs.id ?? '?'} ${spd.toFixed(1)}m/s`;
    const padX = 5, tw = ctx.measureText?.(label)?.width ?? 54;
    ctx.fillStyle = 'rgba(13, 17, 24, 0.82)';
    ctx.fillRect(sx - tw / 2 - padX, sy - 16, tw + padX * 2, 16);
    ctx.strokeStyle = '#fb923c'; ctx.lineWidth = 1;
    ctx.strokeRect(sx - tw / 2 - padX, sy - 16, tw + padX * 2, 16);
    ctx.fillStyle = '#fed7aa';
    ctx.fillText(label, sx - tw / 2, sy - 4);
  }
  ctx.restore();
}

function drawGizmo() {
  if (!gizmoCtx || !gizmoCanvas) return;
  const g = gizmoCtx, w = gizmoCanvas.width, h = gizmoCanvas.height;
  const cx = w / 2, cy = h / 2, len = 30;
  g.clearRect(0, 0, w, h);
  const view3d = is3d();
  const el = view3d ? Number($('elevation')?.value || 42) * Math.PI / 180 : Math.PI / 2;
  const az = view3d ? azimuth : 0;
  const rot = (x, y, z) => {
    const sx = Math.cos(az) * x - Math.sin(az) * y;
    const side = Math.sin(az) * x + Math.cos(az) * y;
    const sy = Math.sin(el) * side + Math.cos(el) * z;
    const depth = -Math.cos(el) * side + Math.sin(el) * z;
    return [cx + sx * len, cy - sy * len, depth];
  };
  const axes = [
    { name: 'X', v: rot(1, 0, 0), color: '#ef4444' },
    { name: 'Y', v: rot(0, 1, 0), color: '#22c55e' },
    { name: 'Z', v: rot(0, 0, 1), color: '#38bdf8' },
  ].sort((a, b) => a.v[2] - b.v[2]);
  g.font = 'bold 10px ui-monospace, monospace';
  g.textAlign = 'center'; g.textBaseline = 'middle';
  for (const a of axes) {
    g.strokeStyle = a.color; g.lineWidth = 2;
    g.beginPath(); g.moveTo(cx, cy); g.lineTo(a.v[0], a.v[1]); g.stroke();
    g.fillStyle = a.color;
    g.beginPath(); g.arc(a.v[0], a.v[1], 8, 0, Math.PI * 2); g.fill();
    g.fillStyle = '#0b0e13';
    g.fillText(a.name, a.v[0], a.v[1] + 0.5);
  }
  g.fillStyle = '#94a3b8';
  g.font = '9px system-ui';
  g.fillText(view3d ? '3D' : 'TOP', cx, h - 8);
}

function fit() {
  if (!data || width <= 100 || height <= 100) return;
  const points = selectedMapLayers().flatMap(({ layer }) => layer.points.filter(finite));
  if (priorVisible()) {
    const { width: pw, height: ph } = priorMap;
    points.push(priorPoint(0, 0), priorPoint(pw, 0), priorPoint(0, ph), priorPoint(pw, ph));
  }
  if (!points.length) return;
  if (finite(data.state.position)) points.push(data.state.position);
  let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
  for (const p of points) {
    minX = Math.min(minX, p[0]); maxX = Math.max(maxX, p[0]);
    minY = Math.min(minY, p[1]); maxY = Math.max(maxY, p[1]);
  }
  center = [(minX + maxX) / 2, (minY + maxY) / 2];
  let extentX = 1, extentY = 1;
  for (const p of points) {
    const q = project(p);
    extentX = Math.max(extentX, Math.abs(q[0]));
    extentY = Math.max(extentY, Math.abs(q[1]));
  }
  zoom = Math.max(0.01, Math.min(2000, (width - 100) / (2 * extentX), (height - 100) / (2 * extentY)));
  hasFit = true;
  draw();
}

function render() {
  ctx.clearRect(0, 0, width, height);
  mapCtx.clearRect(0, 0, width, height);
  if (follow && data && finite(data.state.position)) center = data.state.position.slice(0, 2);
  const cam = currentCamera();
  const step = 10 ** Math.ceil(Math.log10(65 / zoom));
  if ($('scale')) $('scale').textContent = `${is3d() ? '网格' : '2D 网格'} ${step.toPrecision(1)} m`;
  drawGizmo();

  if (!scene && $('grid')?.checked) {
    if (!is3d()) {
      ctx.strokeStyle = '#383d42'; ctx.lineWidth = 1; ctx.beginPath();
      const left = world(0, height)[0], bottom = world(0, height)[1];
      for (let x = Math.ceil(left / step) * step; x < left + width / zoom; x += step) {
        const sx = screen([x, 0])[0]; ctx.moveTo(sx, 0); ctx.lineTo(sx, height);
      }
      for (let y = Math.ceil(bottom / step) * step; y < bottom + height / zoom; y += step) {
        const sy = screen([0, y])[1]; ctx.moveTo(0, sy); ctx.lineTo(width, sy);
      }
      ctx.stroke();
    } else {
      const span = Math.max(width, height) / zoom, z = groundZ();
      for (let x = Math.ceil((center[0] - span / 2) / step) * step; x <= center[0] + span / 2; x += step) {
        line([[x, center[1] - span / 2, z], [x, center[1] + span / 2, z]], '#2a313c', 1);
      }
      for (let y = Math.ceil((center[1] - span / 2) / step) * step; y <= center[1] + span / 2; y += step) {
        line([[center[0] - span / 2, y, z], [center[0] + span / 2, y, z]], '#2a313c', 1);
      }
      line([[0, 0, z], [Math.max(step, 1), 0, z]], '#ef4444', 2);
      line([[0, 0, z], [0, Math.max(step, 1), z]], '#22c55e', 2);
    }
  }

  if (!data) {
    if (scene) {
      scene.draw([], { width, height, dpr: devicePixelRatio || 1, center: [...center, 0], zoom, azimuth,
        elevation: Number($('elevation')?.value || 42) * Math.PI / 180, top: !is3d(), built: cam },
        { showGrid: Boolean($('grid')?.checked), gridStep: step, groundZ: 0 });
    }
    return;
  }

  const layers = selectedMapLayers();
  const spatial = layers.filter(({ id }) => cloudLayer(id) || id === 'occupancy');
  const surfaceEntry = layers.find(l => l.id === 'surface' && l.alpha === 1) || null;
  const esdfEntry = layers.find(l => l.id === 'esdf' && l.alpha === 1) || null;
  const obstacles = ($('obstacles')?.checked !== false && Array.isArray(data.dynamic_obstacles)) ? data.dynamic_obstacles : [];
  const view3d = is3d(), pointSize = Number($('pointSize')?.value || 3);
  const robotFootprint = data.robot_footprint || {};
  const robotBox = ($('robotBox')?.checked !== false && finite(data.state.position)) ? {
    position: data.state.position,
    orientation: data.state.orientation,
    length_m: robotFootprint.length_m || 0.62,
    width_m: robotFootprint.width_m || 0.62,
    height_m: robotFootprint.height_m || 0.45,
    tracking: data.state.status === 1,
  } : null;

  const gpu = scene?.draw(spatial, {
    width, height, dpr: devicePixelRatio || 1,
    center: [...center, groundZ()], zoom, azimuth,
    elevation: Number($('elevation')?.value || 42) * Math.PI / 180,
    top: !view3d, pointSize, colorMode: $('colorMode')?.value || 'turbo', built: cam,
  }, {
    showGrid: Boolean($('grid')?.checked),
    gridStep: step,
    groundZ: groundZ(),
    surfaceLayer: surfaceEntry,
    esdfLayer: esdfEntry,
    obstacles,
    robotBox,
  });

  const showPrior = priorVisible();
  if (showPrior) drawPrior();
  for (const { id, layer, alpha } of layers) {
    if (!gpu) drawMapLayer(id, layer, view3d, pointSize, alpha);
    else if ((id === 'surface' || id === 'esdf') && alpha < 1) drawMapLayer(id, layer, view3d, pointSize, alpha);
  }

  if ($('renderStats')) $('renderStats').textContent = `${gpu ? 'WebGL 3D' : 'Canvas'} · ${actualHz.toFixed(1)} Hz`;
  const currentCount = layers.filter(entry => entry.alpha === 1).length;
  const olderCount = layers.length - currentCount;
  const totalLayers = currentCount + Number(Boolean(showPrior));
  if ($('count')) $('count').textContent = `${totalLayers} 个地图图层` + (olderCount ? ` · ${olderCount} 个历史图层帧` : '');
  if ($('layerActiveBadge')) $('layerActiveBadge').textContent = String(totalLayers);

  for (const [id, key] of liveLayers) {
    const layer = data[key], statusEl = $(`${id}Status`);
    if (!statusEl) continue;
    statusEl.textContent = !layer?.points?.length ? '无数据'
      : matchesFrame(layer) ? layer.points.length.toLocaleString() : '坐标系不符';
  }
  if ($('obstaclesStatus')) $('obstaclesStatus').textContent = `${(data.dynamic_obstacles || []).length} 航迹`;
  if ($('headerObstacles')) {
    const nObs = (data.dynamic_obstacles || []).length;
    $('headerObstacles').textContent = `动态障碍 ${nObs}`;
    $('headerObstacles').classList.toggle('warn', nObs > 0);
  }
  if (priorMap && $('priorStatus')) $('priorStatus').textContent = matchesFrame(priorMap) ? `${priorMap.resolution_m} m/格` : '坐标系不符';

  if ($('trail')?.checked) line(history, '#7389ef', 2);
  if ($('global')?.checked && routeValid(data.global_route)) line(data.global_route.points, '#f2c14e', 3);
  if ($('local')?.checked && routeValid(data.trajectory)) line(data.trajectory.points, '#34d399', 3.2);

  drawObstacleOverlays(obstacles);

  // Active target from backend snapshot
  if (data.goal?.task === 1 && finite(data.goal.target)) {
    const gp = data.goal.target;
    const [gx, gy] = screen(gp);
    if (Number.isFinite(gx)) {
      ctx.save();
      ctx.strokeStyle = 'rgba(244, 114, 182, 0.85)'; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.arc(gx, gy, 10, 0, Math.PI * 2); ctx.stroke();
      ctx.restore();
    }
  }

  // Robot 2D chevron + velocity vector overlay
  if (finite(data.state.position)) {
    const p = data.state.position;
    const [x, y] = screen(p);
    const angle = heading(data.state.orientation);
    const ahead = screen([p[0] + Math.cos(angle), p[1] + Math.sin(angle), p[2]]);
    if (finite(data.state.velocity)) {
      const v = data.state.velocity;
      if (Math.hypot(v[0], v[1]) > 0.05) {
        line([p, [p[0] + v[0] * 0.7, p[1] + v[1] * 0.7, p[2] + 0.15]], '#38bdf8', 2.4);
      }
    }
    ctx.save(); ctx.translate(x, y); ctx.rotate(Math.atan2(ahead[1] - y, ahead[0] - x));
    ctx.fillStyle = data.state.status === 1 ? '#38f5c7' : '#f59e0b';
    ctx.strokeStyle = '#0b1016'; ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.moveTo(14, 0); ctx.lineTo(-9, -8); ctx.lineTo(-5, 0); ctx.lineTo(-9, 8); ctx.closePath();
    ctx.fill(); ctx.stroke(); ctx.restore();
  }

  availableFrames().forEach(drawFrame);

  if (selectedGoal) {
    const p = [selectedGoal.x, selectedGoal.y, selectedGoal.z];
    const a = selectedGoal.yaw;
    const tip = [p[0] + 0.75 * Math.cos(a), p[1] + 0.75 * Math.sin(a), p[2]];
    line([p, tip], '#ff6da8', 4);
    const [x, y] = screen(p);
    ctx.strokeStyle = '#ff6da8'; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(x, y, 8, 0, 2 * Math.PI); ctx.stroke();
  }

  line(marks.map(p => [p[0], p[1], groundZ()]), '#f6dc8e', 2, true);
  ctx.fillStyle = '#f6dc8e';
  for (const p of marks) {
    const [x, y] = screen([p[0], p[1], groundZ()]);
    ctx.beginPath(); ctx.arc(x, y, 5, 0, 2 * Math.PI); ctx.fill();
  }
}

function renderConsole() {
  const container = $('consoleEntries');
  if (!container || typeof document.createElement !== 'function') return;
  const snapEvents = Array.isArray(data?.events) ? data.events : [];
  const merged = snapEvents.length ? snapEvents : serverLogs;
  const filtered = logFilter === 'ALL' ? merged : merged.filter(e => (e.level || 'INFO').toUpperCase() === logFilter);
  if (!filtered.length) {
    container.innerHTML = '<div class="console-empty">暂无匹配的模块运行结果。</div>';
    return;
  }
  const nearBottom = container.scrollHeight - container.scrollTop - container.clientHeight < 28;
  const rows = filtered.slice(-80).map(ev => {
    const t = ev.timestamp_ms ? new Date(ev.timestamp_ms).toTimeString().slice(0, 8) : (ev.time || '--:--:--');
    const lvl = (ev.level || 'INFO').toUpperCase();
    const comp = ev.component || 'app';
    const msg = ev.message || '';
    const row = document.createElement('div');
    row.className = 'log-row';
    const sTime = document.createElement('span'); sTime.className = 'log-time'; sTime.textContent = t;
    const sLvl = document.createElement('span'); sLvl.className = `log-lvl log-lvl-${lvl}`; sLvl.textContent = lvl;
    const sComp = document.createElement('span'); sComp.className = 'log-comp'; sComp.textContent = `[${comp}]`;
    const sMsg = document.createElement('span'); sMsg.className = 'log-msg'; sMsg.textContent = msg;
    row.append(sTime, sLvl, sComp, sMsg);
    return row;
  });
  container.replaceChildren(...rows);
  if (nearBottom) container.scrollTop = container.scrollHeight;
}

async function pollLogs() {
  const now = performance.now();
  if (now - lastLogFetch < 1500) return;
  lastLogFetch = now;
  try {
    const res = await fetch('/api/logs', { cache: 'no-store' });
    if (!res.ok) return;
    const payload = await res.json();
    if (payload.file && $('consoleLogPath')) {
      logFilePath = payload.file;
      $('consoleLogPath').textContent = `本地全量日志：${payload.file}`;
    }
    if (Array.isArray(payload.records)) {
      serverLogs = payload.records;
      if (!data?.events?.length) renderConsole();
    }
  } catch { /* optional log endpoint */ }
}

function setConnection() {
  const age = data ? data.age_ms + performance.now() - receivedAt : Infinity;
  const inputAge = data ? data.state_age_ms + age : Infinity;
  const stale = age > 3000 || inputAge > 3000 || data?.stale;
  if ($('connection')) {
    $('connection').textContent = paused ? '显示已暂停' : networkError || (stale ? '数据已过期' : `实时连接 · ${actualHz.toFixed(1)} Hz`);
    $('connection').classList.toggle('live', !paused && !networkError && !stale);
  }
  if ($('age')) $('age').textContent = data ? `${(Math.max(age, inputAge) / 1000).toFixed(1)} s${paused ? ' · 已冻结' : ''}` : '—';
}

function goalUnavailableReason() {
  if (paused) return '显示已暂停，请恢复实时显示后发送目标。';
  if (networkError) return '网页连接已断开，请检查网页服务。';
  if (!data) return '尚未收到导航状态，请等待导航或仿真启动。';
  if (data.goal?.status === 'stopped') return '导航或仿真已停止，请重新启动对应进程后发送目标。';
  const age = (data.age_ms ?? 0) + (data.state_age_ms ?? 0) + performance.now() - receivedAt;
  if (data.stale || age > 3000) return '定位数据已过期，请检查导航或仿真进程是否仍在运行。';
  if (!data.accepts_goals) return '当前为只读模式：实机自主导航需启用 web_goals；仿真请通过 runSimulation.sh 启动。';
  if (data.state.status !== 1) return '定位尚未就绪，暂时不能发送目标。';
  return '';
}

function update(next) {
  const key = `${next.state.session}/${next.state.frame}`;
  if (identity !== key) {
    history = []; layerHistory.clear(); marks = []; hasFit = false; lastSequence = '';
    identity = key; selectedGoal = null; goalIdentity = ''; pendingTask = '';
    setGoalPicking(false);
    if ($('measurement')) $('measurement').textContent = '开启测距后在 3D/2D 地图上点击两点。';
  }
  if (next.published_ms !== lastPublished) { rateCount++; lastPublished = next.published_ms; }
  const now = performance.now();
  if (now - rateStart >= 1000) { actualHz = rateCount * 1000 / (now - rateStart); rateCount = 0; rateStart = now; }
  data = next; receivedAt = now;
  recordMapLayers(now);
  if (next.state.sequence !== lastSequence) {
    if (finite(next.state.position) && next.state.status === 1) history.push([...next.state.position]);
    if (history.length > 5000) history.shift();
    lastSequence = next.state.sequence;
  }
  if ($('empty')) $('empty').hidden = true;
  const s = next.state;
  const available = new Set(availableFrames().map(f => f.name));
  for (const name of frameNames) {
    const control = $(`frame-${name}`);
    if (control) { control.disabled = !available.has(name); control.title = available.has(name) ? '' : '没有已标定的变换'; }
  }
  const locText = states[s.status] || '未知';
  if ($('localization')) $('localization').textContent = locText;
  if ($('headerLocalization')) {
    $('headerLocalization').textContent = `定位 ${locText}`;
    $('headerLocalization').classList.toggle('ok', s.status === 1);
    $('headerLocalization').classList.toggle('warn', s.status !== 1);
  }
  if ($('position')) $('position').textContent = finite(s.position) ? s.position.map(v => v.toFixed(2)).join(' / ') : '无效';
  if ($('yaw')) $('yaw').textContent = (heading(s.orientation) * 180 / Math.PI).toFixed(1);
  if ($('speed')) $('speed').textContent = finite(s.velocity) ? Math.hypot(...s.velocity).toFixed(2) : '无效';
  if ($('session')) $('session').textContent = s.session;
  if ($('sequence')) $('sequence').textContent = s.sequence;
  if ($('frame')) $('frame').textContent = `参考系 ${frames[s.frame] || '未知'}`;
  if ($('planning')) $('planning').textContent = `${next.trajectory.recovering ? '低速脱困 · ' : ''}${plans[next.global_route.status] || '未知'} / ${plans[next.trajectory.status] || '未知'}`;
  if ($('mode')) $('mode').textContent = frames[s.frame] || '未知';
  if ($('goalBadge')) $('goalBadge').textContent = next.goal?.status || (next.accepts_goals ? '就绪' : '只读');

  const unavailable = goalUnavailableReason();
  if (unavailable) {
    if ($('goalStatus')) $('goalStatus').textContent = unavailable;
  } else if (pendingTask && next.goal?.task_id === pendingTask) {
    const statusMap = { accepted: '已接收', cancelled: '已取消并保持停车', expired: '目标已过期', rejected: '请求被拒绝', session_changed: '会话变化，已停车' };
    const status = statusMap[next.goal.status] || next.goal.status;
    if ($('goalStatus')) $('goalStatus').textContent = `任务 ${pendingTask} · ${status} · ${plans[next.trajectory.status] || '等待规划'}`;
  }
  if (Array.isArray(next.events) && next.events.length) renderConsole();
  if (!hasFit) fit();
  draw();
}

async function poll() {
  const started = performance.now();
  const controller = new AbortController();
  const timeout = setTimeout(() => controller.abort(), 2500);
  try {
    const response = await fetch('/api/snapshot', { cache: 'no-store', signal: controller.signal });
    const next = await response.json();
    if (!response.ok) throw new Error(next.error || '快照读取失败');
    networkError = '';
    if (!paused) update(next);
  } catch (error) {
    networkError = error.name === 'AbortError' ? '读取超时，请检查网络和导航进程' : error.message || '服务连接中断';
  } finally { clearTimeout(timeout); }
  pollLogs();
  setConnection();
  setTimeout(poll, Math.max(0, Number($('refresh')?.value || 50) - (performance.now() - started)));
}

new ResizeObserver(() => {
  const box = canvas.getBoundingClientRect(), dpr = devicePixelRatio || 1;
  width = box.width; height = box.height;
  canvas.width = mapCanvas.width = width * dpr;
  canvas.height = mapCanvas.height = height * dpr;
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  mapCtx.setTransform(dpr, 0, 0, dpr, 0, 0);
  if (!hasFit) fit();
  draw();
}).observe(canvas);

canvas.addEventListener('wheel', event => {
  event.preventDefault();
  const box = canvas.getBoundingClientRect(), x = event.clientX - box.left, y = event.clientY - box.top;
  const before = world(x, y);
  zoom = Math.max(0.01, Math.min(2000, zoom * Math.exp(-event.deltaY * 0.001)));
  currentCamera();
  const after = world(x, y);
  if (Number.isFinite(before[0]) && Number.isFinite(after[0])) {
    center[0] += before[0] - after[0];
    center[1] += before[1] - after[1];
  }
  follow = false;
  if ($('follow')) $('follow').setAttribute('aria-pressed', 'false');
  draw();
}, { passive: false });

canvas.addEventListener('pointerdown', event => {
  const box = canvas.getBoundingClientRect();
  currentCamera();
  const start = world(event.clientX - box.left, event.clientY - box.top);
  drag = {
    x: event.clientX, y: event.clientY, center: [...center], start,
    azimuth, elevation: Number($('elevation')?.value || 42),
    pan: event.button === 2 || event.button === 1 || event.shiftKey, moved: false,
  };
  if (pickingGoal && event.button === 0 && !event.shiftKey && data) {
    selectedGoal = { x: start[0], y: start[1], z: groundZ(), yaw: 0 };
    goalIdentity = identity;
    fillGoal();
    draw();
  }
  canvas.setPointerCapture(event.pointerId);
});

canvas.addEventListener('pointermove', event => {
  const box = canvas.getBoundingClientRect();
  currentCamera();
  const p = world(event.clientX - box.left, event.clientY - box.top);
  if ($('coordinates')) {
    $('coordinates').textContent = Number.isFinite(p[0])
      ? `X ${p[0].toFixed(2)} / Y ${p[1].toFixed(2)} / Z ${groundZ().toFixed(2)} m`
      : '三维轨道视图';
  }
  if (drag && pickingGoal && !drag.pan && selectedGoal) {
    const dx = p[0] - drag.start[0], dy = p[1] - drag.start[1];
    if (Math.hypot(dx, dy) > 0.02) selectedGoal.yaw = Math.atan2(dy, dx);
    fillGoal(); draw();
  } else if (drag && is3d()) {
    if (drag.pan) {
      const dx = -(event.clientX - drag.x) / zoom;
      const dy = (event.clientY - drag.y) / zoom / Math.max(0.2, Math.sin(Number($('elevation')?.value || 42) * Math.PI / 180));
      center = [
        drag.center[0] + Math.cos(azimuth) * dx + Math.sin(azimuth) * dy,
        drag.center[1] - Math.sin(azimuth) * dx + Math.cos(azimuth) * dy,
      ];
      follow = false; if ($('follow')) $('follow').setAttribute('aria-pressed', 'false');
    } else if (!measuring) {
      azimuth = drag.azimuth + (event.clientX - drag.x) * 0.008;
      if ($('elevation')) $('elevation').value = Math.max(8, Math.min(88, drag.elevation + (event.clientY - drag.y) * 0.3));
    }
    draw();
  } else if (drag && !measuring) {
    follow = false; if ($('follow')) $('follow').setAttribute('aria-pressed', 'false');
    center = [drag.center[0] - (event.clientX - drag.x) / zoom, drag.center[1] + (event.clientY - drag.y) / zoom];
    draw();
  }
});

canvas.addEventListener('pointerup', event => {
  if (drag && pickingGoal && !drag.pan && selectedGoal) {
    setGoalPicking(false);
    if ($('autoSendGoal')?.checked && !goalUnavailableReason()) {
      sendGoal('go');
    } else if ($('goalStatus')) {
      $('goalStatus').textContent = `已选择目标 (${selectedGoal.x.toFixed(2)}, ${selectedGoal.y.toFixed(2)})，请点击发送目标。`;
    }
  }
  if (drag && measuring && data && Math.hypot(event.clientX - drag.x, event.clientY - drag.y) < 6) {
    const box = canvas.getBoundingClientRect();
    currentCamera();
    if (marks.length === 2) marks = [];
    marks.push(world(event.clientX - box.left, event.clientY - box.top));
    if ($('measurement')) {
      $('measurement').textContent = marks.length === 2
        ? `距离 ${Math.hypot(marks[1][0] - marks[0][0], marks[1][1] - marks[0][1]).toFixed(3)} m`
        : '已选起点，请选择终点。';
    }
    draw();
  }
  drag = null;
});
canvas.addEventListener('pointercancel', () => { drag = null; });

function syncToolbarState() {
  if ($('toolInteract')) $('toolInteract').setAttribute('aria-pressed', String(!pickingGoal && !measuring));
  if ($('toolGoal')) $('toolGoal').setAttribute('aria-pressed', String(pickingGoal));
  if ($('toolMeasure')) $('toolMeasure').setAttribute('aria-pressed', String(measuring));
}

function setGoalPicking(enabled) {
  pickingGoal = enabled;
  if ($('pickGoal')) {
    $('pickGoal').setAttribute('aria-pressed', String(enabled));
    $('pickGoal').textContent = enabled ? '正在选点 · 点击退出 (Esc)' : '🎯 3D/2D 选点设航向 (G)';
  }
  canvas.classList.toggle('goal-picking', enabled);
  if ($('viewHint')) {
    $('viewHint').textContent = enabled
      ? '2D Nav Goal · 在地面按下选点，拖动设航向（3D/2D 均可用）'
      : measuring ? '两点测距模式 · 点击地面两点测量水平距离'
      : is3d() ? '3D 透视视图 · 左键旋转 / 右键或 Shift 平移 / 滚轮缩放'
      : '2D 正交俯视 · 拖动平移 / 滚轮缩放';
  }
  syncToolbarState();
}

function startGoalPicking() {
  measuring = false;
  if ($('measure')) $('measure').setAttribute('aria-pressed', 'false');
  selectedGoal = null; goalIdentity = ''; pendingTask = '';
  setGoalPicking(true);
  if ($('goalStatus')) $('goalStatus').textContent = '在地图上按下选择位置，拖动设置航向。';
  draw();
}

function setMeasuring(enabled) {
  setGoalPicking(false);
  measuring = enabled;
  if ($('measure')) $('measure').setAttribute('aria-pressed', String(enabled));
  if ($('viewHint')) {
    $('viewHint').textContent = enabled ? '两点测距模式 · 点击地面两点测量水平距离'
      : is3d() ? '3D 透视视图 · 左键旋转 / 右键或 Shift 平移 / 滚轮缩放'
      : '2D 正交俯视 · 拖动平移 / 滚轮缩放';
  }
  syncToolbarState();
}

if ($('fit')) $('fit').onclick = fit;
if ($('camIso')) $('camIso').onclick = () => {
  if ($('view')) $('view').value = '3d';
  azimuth = -0.65;
  if ($('elevation')) $('elevation').value = '42';
  draw();
};
if ($('camTop')) $('camTop').onclick = () => {
  if ($('view')) $('view').value = 'top';
  draw();
};
if (gizmoCanvas) {
  gizmoCanvas.addEventListener('click', () => {
    if (is3d()) {
      if ($('view')) $('view').value = 'top';
    } else {
      if ($('view')) $('view').value = '3d';
      azimuth = -0.65;
      if ($('elevation')) $('elevation').value = '42';
    }
    draw();
  });
}
if ($('toolInteract')) $('toolInteract').onclick = () => { setGoalPicking(false); setMeasuring(false); draw(); };
if ($('toolGoal')) $('toolGoal').onclick = () => { if (pickingGoal) setGoalPicking(false); else startGoalPicking(); };
if ($('toolMeasure')) $('toolMeasure').onclick = () => { setMeasuring(!measuring); };
if ($('toggleConsole')) $('toggleConsole').onclick = () => {
  const drawer = $('consoleDrawer');
  if (!drawer) return;
  const collapsed = drawer.classList.toggle('collapsed');
  $('toggleConsole').setAttribute('aria-pressed', String(!collapsed));
};
if (typeof document.querySelectorAll === 'function') {
  document.querySelectorAll('.log-filter').forEach(btn => {
    btn.onclick = () => {
      logFilter = btn.dataset.level || 'ALL';
      document.querySelectorAll('.log-filter').forEach(b => b.classList.toggle('active', b === btn));
      renderConsole();
    };
  });
}
if ($('toggleSidebar')) $('toggleSidebar').onclick = () => {
  const sidebar = $('debugSidebar'), hidden = !sidebar.hidden;
  sidebar.hidden = hidden;
  $('navigationLayout')?.classList.toggle('sidebar-collapsed', hidden);
  $('toggleSidebar').setAttribute('aria-expanded', String(!hidden));
  $('toggleSidebar').textContent = hidden ? '☰ 展开' : '☰ 图层';
};
if ($('mapDecay')) $('mapDecay').onchange = () => { if (data) recordMapLayers(paused ? pausedAt : performance.now()); draw(); };
if ($('colorMode')) $('colorMode').onchange = draw;
if ($('follow')) $('follow').onclick = () => { follow = !follow; $('follow').setAttribute('aria-pressed', String(follow)); draw(); };
if ($('pause')) $('pause').onclick = () => {
  paused = !paused; pausedAt = performance.now();
  $('pause').setAttribute('aria-pressed', String(paused));
  $('pause').textContent = paused ? '恢复' : '暂停';
  setConnection(); draw();
};
if ($('measure')) $('measure').onclick = () => setMeasuring(!measuring);
if ($('clear')) $('clear').onclick = () => { marks = []; if ($('measurement')) $('measurement').textContent = '开启测距后在 3D/2D 地图上点击两点。'; draw(); };

for (const id of ['trail', 'global', 'local', 'grid', 'obstacles', 'robotBox']) {
  if ($(id)) $(id).onchange = draw;
}
for (const id of [...liveLayers.map(([id]) => id), 'prior']) {
  const control = $(id);
  if (!control) continue;
  const storageKey = `pure-nav.map-layer.${id}`;
  try {
    const saved = sessionStorage.getItem(storageKey);
    if (saved !== null) control.checked = saved === 'true';
  } catch { /* ignore */ }
  control.onchange = () => {
    try { sessionStorage.setItem(storageKey, String(control.checked)); } catch { /* ignore */ }
    if (!hasFit) fit();
    draw();
  };
}

if ($('export')) $('export').onclick = () => {
  if (!data) { if ($('measurement')) $('measurement').textContent = '尚无快照可导出。'; return; }
  const url = URL.createObjectURL(new Blob([JSON.stringify(data, null, 2)], { type: 'application/json' }));
  const link = document.createElement('a'); link.href = url; link.download = `navigation-${data.state.sequence}.json`;
  link.click(); setTimeout(() => URL.revokeObjectURL(url), 1000);
};

setInterval(() => {
  setConnection();
  if (!paused && decayMs()) draw();
}, 250);
poll();

function fillGoal() {
  for (const [id, key] of [['goalX', 'x'], ['goalY', 'y'], ['goalZ', 'z']]) {
    if ($(id)) $(id).value = selectedGoal[key].toFixed(3);
  }
  if ($('goalYaw')) $('goalYaw').value = (selectedGoal.yaw * 180 / Math.PI).toFixed(1);
}

if ($('pickGoal')) $('pickGoal').onclick = () => {
  if (pickingGoal) {
    setGoalPicking(false);
    if ($('goalStatus')) $('goalStatus').textContent = '已退出选点模式。';
  } else startGoalPicking();
};

for (const id of ['goalX', 'goalY', 'goalZ', 'goalYaw']) {
  if ($(id)) $(id).oninput = () => {
    selectedGoal = {
      x: Number($('goalX').value), y: Number($('goalY').value),
      z: Number($('goalZ').value), yaw: Number($('goalYaw').value) * Math.PI / 180,
    };
    goalIdentity = identity; pendingTask = ''; setGoalPicking(false);
    if ($('goalStatus')) $('goalStatus').textContent = '目标已更新，请点击发送目标。';
    draw();
  };
}

async function sendGoal(action) {
  const unavailable = goalUnavailableReason();
  if (unavailable) {
    if ($('goalStatus')) $('goalStatus').textContent = `无法发送：${unavailable}`;
    return;
  }
  if (action === 'go' && (!selectedGoal || goalIdentity !== identity)) {
    startGoalPicking(); return;
  }
  const target = action === 'cancel' ? { x: 0, y: 0, z: 0, yaw: 0 } : selectedGoal;
  try {
    const response = await fetch('/api/goal', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json', 'X-Pure-Nav': '1' },
      body: JSON.stringify({ ...target, action, frame: data.state.frame, session: data.state.session }),
      signal: AbortSignal.timeout(3000),
    });
    const result = await response.json();
    if (!response.ok) throw new Error(result.error || '请求失败');
    pendingTask = result.task_id;
    if ($('goalStatus')) $('goalStatus').textContent = `任务 ${pendingTask} 已排队，等待导航进程接收。`;
  } catch (error) {
    if ($('goalStatus')) $('goalStatus').textContent = `发送失败：${error.message}`;
  }
}

if ($('sendGoal')) $('sendGoal').onclick = () => sendGoal('go');
if ($('cancelGoal')) $('cancelGoal').onclick = () => sendGoal('cancel');

async function sendMotion(mode) {
  const unavailable = goalUnavailableReason();
  if (unavailable) {
    if ($('goalStatus')) $('goalStatus').textContent = `无法切换模式：${unavailable}`;
    return;
  }
  const rate = mode === 'spin' ? Number($('spinRate').value) : 0;
  if (mode === 'spin' && (!Number.isFinite(rate) || rate === 0)) {
    if ($('goalStatus')) $('goalStatus').textContent = '小陀螺角速度必须为非零有限值。';
    return;
  }
  try {
    const response = await fetch('/api/motion', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json', 'X-Pure-Nav': '1' },
      body: JSON.stringify({ mode, spin_rate_rps: rate, frame: data.state.frame, session: data.state.session }),
      signal: AbortSignal.timeout(3000),
    });
    const result = await response.json();
    if (!response.ok) throw new Error(result.error || '切换失败');
    if ($('goalStatus')) {
      $('goalStatus').textContent = mode === 'spin' ? `已切换至小陀螺模式（${rate.toFixed(1)} rad/s）。` : '已切换至常规导航模式。';
    }
  } catch (error) {
    if ($('goalStatus')) $('goalStatus').textContent = `模式切换失败：${error.message}`;
  }
}

if ($('modeNormal')) $('modeNormal').onclick = () => sendMotion('normal');
if ($('modeSpin')) $('modeSpin').onclick = () => sendMotion('spin');
if ($('view')) $('view').onchange = () => { setGoalPicking(false); setMeasuring(false); draw(); };
if ($('elevation')) $('elevation').oninput = draw;
if ($('pointSize')) $('pointSize').oninput = draw;
canvas.addEventListener('contextmenu', event => event.preventDefault());

if (typeof document.createElement === 'function' && $('frameLayers')) {
  for (const name of frameNames) {
    const label = document.createElement('label'), input = document.createElement('input');
    input.type = 'checkbox'; input.checked = true; input.id = `frame-${name}`;
    input.onchange = () => { if (input.checked) frameVisible.add(name); else frameVisible.delete(name); draw(); };
    label.append(input, document.createTextNode(` ${name}`));
    $('frameLayers').append(label);
  }
  loadPrior();
}

// Auto-resolve autoaim port link based on current hostname
if (typeof location !== 'undefined' && $('autoaimLink')) {
  $('autoaimLink').href = `${location.protocol}//${location.hostname}:8081`;
}

if (typeof window !== 'undefined' && typeof window.addEventListener === 'function') {
  window.addEventListener('keydown', event => {
    const tag = event.target?.tagName;
    if (tag === 'INPUT' || tag === 'SELECT' || tag === 'TEXTAREA' || event.ctrlKey || event.metaKey || event.altKey) return;
    const key = event.key.toLowerCase();
    if (key === 'r') { fit(); draw(); }
    else if (key === 'f') { $('follow')?.click(); }
    else if (key === ' ') { event.preventDefault(); $('pause')?.click(); }
    else if (key === 'g') { $('pickGoal')?.click(); }
    else if (key === 'm') { $('measure')?.click(); }
    else if (key === 'v') {
      if ($('view')) { $('view').value = is3d() ? 'top' : '3d'; $('view').onchange(); }
    } else if (key === 'escape') {
      if (pickingGoal) { setGoalPicking(false); if ($('goalStatus')) $('goalStatus').textContent = '已退出选点模式。'; }
      if (measuring) setMeasuring(false);
      draw();
    }
  });
}
