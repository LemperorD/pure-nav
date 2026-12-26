'use strict';
const $ = id => document.getElementById(id);
const canvas = $('map'), ctx = canvas.getContext('2d');
const mapCanvas = $('mapLayers'), mapCtx = mapCanvas.getContext('2d');
let scene = null;
try { scene = new MapScene($('scene')); } catch { /* Canvas fallback for older devices. */ }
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
let pickingGoal = false, selectedGoal = null, goalIdentity = '', pendingTask = '', azimuth = -.6;
let receivedAt = 0, networkError = '等待导航数据';
const finite = p => Array.isArray(p) && p.length >= 3 && p.every(Number.isFinite);
const is3d = () => $('view').value === '3d';
function project(p) {
  const x = p[0] - center[0], y = p[1] - center[1];
  const z = (p[2] || 0) - (data?.state?.position?.[2] || 0);
  if (!is3d()) return [x, y, z];
  const angle = Number($('elevation').value || 45) * Math.PI / 180;
  const side = Math.sin(azimuth) * x + Math.cos(azimuth) * y;
  return [Math.cos(azimuth) * x - Math.sin(azimuth) * y,
    Math.sin(angle) * side + Math.cos(angle) * z,
    -Math.cos(angle) * side + Math.sin(angle) * z];
}
const screen = p => { const q = project(p); return [width / 2 + q[0] * zoom, height / 2 - q[1] * zoom]; };
let priorMap = null, priorImage = null;
const frameNames = ['map','odom','base_footprint','chassis','gimbal','gimbal_yaw','gimbal_pitch','lidar','imu','camera'];
const frameVisible = new Set(frameNames);
const liveLayers = [['surface', 'surface'], ['esdf', 'esdf'], ['occupancy', 'occupancy'], ['points', 'map'], ['scan', 'scan']];
const cloudLayer = id => id === 'points' || id === 'scan';
const terrainColors = ['#283343','#58b883','#e9c75b','#f1944c','#f15972','#e33f5c','#53dfdc','#a577cc','#8594a8'];
const layerHistory = new Map();
const maxLayerFrames = 8;
const historyPointLimit = 5000;
let pausedAt = 0;
const matchesFrame = layer => layer && data && layer.frame === data.state.frame;
const decayMs = () => Number($('mapDecay').value) || 0;
const layerVersion = layer => layer.sequence === undefined ? layer :
  `${layer.session}/${layer.frame}/${layer.sequence}/${layer.stamp_ns}`;

function archiveLayer(layer) {
  const stride = Math.ceil(layer.points.length / historyPointLimit);
  if (stride <= 1) return layer;
  const sampled = {...layer, points: []};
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
    if (!decay || !matchesFrame(layer) || !layer.points?.length) {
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
    entries.push({layer, version, until: Infinity});
    layerHistory.set(id, entries);
  }
}

function selectedMapLayers() {
  const now = paused ? pausedAt : performance.now();
  const decay = decayMs();
  return liveLayers.flatMap(([id, key]) => {
    const layer = data?.[key];
    if (!$(id).checked || !matchesFrame(layer) || !layer.points?.length) return [];
    const current = {id, layer, alpha: 1, bufferKey: id};
    if (!decay) return [current];
    const entries = (layerHistory.get(id) || []).filter(entry => now - entry.until < decay);
    layerHistory.set(id, entries);
    const older = entries.slice(0, -1).map(entry => ({id, layer: entry.layer,
      alpha: .55 * Math.max(0, 1 - (now - entry.until) / decay), bufferKey: entry}));
    return [...older, current];
  });
}
const priorVisible = () => $('prior').checked && priorImage && matchesFrame(priorMap);
function priorPoint(x,y) {
  const [ox,oy,a]=priorMap.origin, r=priorMap.resolution_m;
  return [ox+r*(Math.cos(a)*x-Math.sin(a)*y),oy+r*(Math.sin(a)*x+Math.cos(a)*y),0];
}
function drawPrior() {
  const a=screen(priorPoint(0,priorMap.height)), b=screen(priorPoint(priorMap.width,priorMap.height)), c=screen(priorPoint(0,0));
  mapCtx.save(); mapCtx.globalAlpha=.48;
  mapCtx.transform((b[0]-a[0])/priorMap.width,(b[1]-a[1])/priorMap.width,
    (c[0]-a[0])/priorMap.height,(c[1]-a[1])/priorMap.height,a[0],a[1]);
  mapCtx.drawImage(priorImage,0,0,priorMap.width,priorMap.height); mapCtx.restore();
}
function drawFrame(frame) {
  if (!frameVisible.has(frame.name) || !finite(frame.position)) return;
  const q=frame.orientation;
  if (!Array.isArray(q) || q.length!==4 || !q.every(Number.isFinite)) return;
  const [x,y,z,w]=q, p=frame.position;
  const axes=[[1-2*(y*y+z*z),2*(x*y+w*z),2*(x*z-w*y)],
    [2*(x*y-w*z),1-2*(x*x+z*z),2*(y*z+w*x)],
    [2*(x*z+w*y),2*(y*z-w*x),1-2*(x*x+y*y)]];
  axes.forEach((axis,i)=>line([p,p.map((v,k)=>v+axis[k]*.5)],['#f16e6e','#67df96','#6a9fff'][i],2));
  const pixel=screen(p); ctx.fillStyle='#dce8fa'; ctx.fillText(frame.name,pixel[0]+5,pixel[1]-7);
}
function availableFrames() {
  const result=[...(data?.frames || [])];
  const root=frames[data?.state.frame]?.toLowerCase();
  if (root && !result.some(f=>f.name===root)) result.push({name:root,position:[0,0,0],orientation:[0,0,0,1]});
  if (!result.some(f=>f.name==='chassis') && data?.state.tracked_frame===3)
    result.push({name:'chassis',position:data.state.position,orientation:data.state.orientation});
  return result;
}
async function loadPrior() {
  try {
    const response=await fetch('/api/prior-map'); const value=await response.json();
    if (!response.ok || value.unavailable) { $('priorStatus').textContent='未配置'; return; }
    const decoded=new Image(); decoded.src=value.data_url; await decoded.decode();
    priorMap=value; priorImage=decoded;
    $('priorStatus').title = `${value.name} · 仅作参考，规划使用实时地形`;
    if (!hasFit) fit();
    draw();
  } catch { $('priorStatus').textContent='读取失败'; }
}

function drawVoxel(p, size) {
  const h = size / 2;
  const corners = [];
  for (let z = -1; z <= 1; z += 2) for (let y = -1; y <= 1; y += 2) for (let x = -1; x <= 1; x += 2)
    corners.push([p[0] + h*x, p[1] + h*y, p[2] + h*z]);
  const faces = [[0,1,3,2],[4,6,7,5],[0,4,5,1],[2,3,7,6],[0,2,6,4],[1,5,7,3]];
  const sorted = faces.map((face, i) => ({face, i, depth: face.reduce((n,k) => n + project(corners[k])[2], 0)})).sort((a,b) => a.depth-b.depth);
  for (const {face, i} of sorted) {
    mapCtx.fillStyle = ['#486b8c','#91b6d7','#5a83a8','#6a97bd','#527a9b','#79a5c9'][i];
    mapCtx.beginPath(); face.forEach((k,j) => {const [x,y]=screen(corners[k]); if (!j) mapCtx.moveTo(x,y); else mapCtx.lineTo(x,y);}); mapCtx.closePath(); mapCtx.fill();
  }
}
function drawMapLayer(id, layer, view3d, pointSize, alpha) {
  const samples = [];
  // 保留原始索引，保证地形类型和距离值在过滤、排序后仍对应同一个点。
  for (const [index, point] of layer.points.entries()) {
    if (!finite(point)) continue;
    const [x, y, depth] = project(point);
    const sx = width / 2 + x * zoom, sy = height / 2 - y * zoom;
    if (sx < -50 || sx > width + 50 || sy < -50 || sy > height + 50) continue;
    samples.push({index, point, depth, sx, sy});
  }
  if (view3d) samples.sort((a, b) => a.depth - b.depth);
  const cellSize = (layer.resolution_m || .2) * zoom;
  mapCtx.save();
  mapCtx.globalAlpha = alpha * (id === 'surface' ? .45 : .85);
  mapCtx.fillStyle = '#7fa8cd';
  for (const {index, point, sx, sy} of samples) {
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
      const level = Math.max(0, Math.min(1, point[2] * .12 + .35));
      mapCtx.fillStyle = `hsl(${190 - 141 * level} 65% ${51 + 24 * level}%)`;
    }
    if (id === 'scan') mapCtx.fillStyle = '#83ebf0';
    const size = cloudLayer(id) ? pointSize : Math.max(2, cellSize * (id === 'esdf' ? .45 : 1));
    mapCtx.fillRect(sx - size / 2, sy - size / 2, size, size);
  }
  mapCtx.restore();
}
const world = (x, y) => [center[0] + (x - width / 2) / zoom, center[1] - (y - height / 2) / zoom];
const heading = q => Array.isArray(q) && q.length === 4 && q.every(Number.isFinite)
  ? Math.atan2(2 * (q[3] * q[2] + q[0] * q[1]), 1 - 2 * (q[1] ** 2 + q[2] ** 2)) : 0;
function routeValid(route) {
  try { return data.state.status === 1 && route.status === 1 && route.frame === data.state.frame &&
    BigInt(route.stamp_ns) <= BigInt(data.state.stamp_ns) && BigInt(route.valid_until_ns) >= BigInt(data.state.stamp_ns); }
  catch { return false; }
}
function line(points, color, size = 2) {
  ctx.strokeStyle = color; ctx.lineWidth = size; ctx.beginPath();
  let started = false;
  for (const p of points) {
    if (!finite(p)) { started = false; continue; }
    const [x, y] = screen(p);
    if (!started) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    started = true;
  }
  ctx.stroke();
}
function fit() {
  // 首次 fetch 可能早于 ResizeObserver；零尺寸适配会把 zoom 锁死到 .01。
  if (!data || width <= 100 || height <= 100) return;
  const points = selectedMapLayers().flatMap(({layer}) => layer.points.filter(finite));
  if (priorVisible()) {
    const {width, height} = priorMap;
    points.push(priorPoint(0, 0), priorPoint(width, 0), priorPoint(0, height), priorPoint(width, height));
  }
  if (!points.length) return; // 等地图真正到来再进行首次自动适配。
  if (finite(data.state.position)) points.push(data.state.position);
  let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
  for (const p of points) { minX = Math.min(minX,p[0]); maxX = Math.max(maxX,p[0]); minY = Math.min(minY,p[1]); maxY = Math.max(maxY,p[1]); }
  center = [(minX+maxX)/2,(minY+maxY)/2];
  let extentX = 1, extentY = 1;
  for (const p of points) {
    const q = project(p); extentX = Math.max(extentX,Math.abs(q[0])); extentY = Math.max(extentY,Math.abs(q[1]));
  }
  zoom = Math.max(.01, Math.min(2000,(width-100)/(2*extentX),(height-100)/(2*extentY)));
  hasFit = true; draw();
}
function render() {
  ctx.clearRect(0, 0, width, height);
  mapCtx.clearRect(0, 0, width, height);
  if (follow && data && finite(data.state.position)) center = data.state.position.slice(0, 2);
  const step = 10 ** Math.ceil(Math.log10(65 / zoom));
  if ($('grid').checked && !is3d()) {
    ctx.strokeStyle = '#383d42'; ctx.lineWidth = 1; ctx.beginPath();
    const left = world(0, height)[0], bottom = world(0, height)[1];
    for (let x = Math.ceil(left / step) * step; x < left + width / zoom; x += step) {
      const sx = screen([x, 0])[0]; ctx.moveTo(sx, 0); ctx.lineTo(sx, height);
    }
    for (let y = Math.ceil(bottom / step) * step; y < bottom + height / zoom; y += step) {
      const sy = screen([0, y])[1]; ctx.moveTo(0, sy); ctx.lineTo(width, sy);
    }
    ctx.stroke();
  }
  $('scale').textContent = `${is3d() ? '比例参考' : '网格'} ${step.toPrecision(1)} m`;
  if (is3d() && $('grid').checked) {
    const span = Math.max(width, height) / zoom;
    const z = 0;
    for (let x = Math.ceil((center[0]-span/2)/step)*step; x <= center[0]+span/2; x += step)
      line([[x,center[1]-span/2,z],[x,center[1]+span/2,z]], Math.abs(x) < 1e-6 ? '#525b68' : '#303640', Math.abs(x) < 1e-6 ? 1.5 : 1);
    for (let y = Math.ceil((center[1]-span/2)/step)*step; y <= center[1]+span/2; y += step)
      line([[center[0]-span/2,y,z],[center[0]+span/2,y,z]], Math.abs(y) < 1e-6 ? '#525b68' : '#303640', Math.abs(y) < 1e-6 ? 1.5 : 1);
    // RViz-style world origin axes (X red, Y green).
    const axisLen = Math.max(step, 1);
    line([[0,0,z],[axisLen,0,z]], '#ef4444', 2);
    line([[0,0,z],[0,axisLen,z]], '#22c55e', 2);
  }
  if (!data) return;
  const layers = selectedMapLayers();
  const spatial = layers.filter(({id}) => cloudLayer(id) || id === 'occupancy');
  const view3d = is3d(), pointSize = Number($('pointSize').value || 3);
  const gpu = scene?.draw(spatial, {width, height, dpr: devicePixelRatio || 1,
    center: [...center, data.state.position?.[2] || 0], zoom, azimuth,
    elevation: Number($('elevation').value || 45) * Math.PI / 180, top: !view3d, pointSize});
  const showPrior = priorVisible();
  if (showPrior) drawPrior();
  for (const {id, layer, alpha} of layers) {
    if (!gpu || id === 'surface' || id === 'esdf') drawMapLayer(id, layer, view3d, pointSize, alpha);
  }
  $('renderStats').textContent = `${gpu && spatial.length ? 'WebGL' : 'Canvas'} · ${actualHz.toFixed(1)} Hz 数据`;
  const currentCount = layers.filter(entry => entry.alpha === 1).length;
  const olderCount = layers.length - currentCount;
  $('count').textContent = `${currentCount + Number(Boolean(showPrior))} 个地图图层` +
    (olderCount ? ` · ${olderCount} 个历史图层帧` : '');
  for (const [id, key] of liveLayers) {
    const layer = data[key];
    $(`${id}Status`).textContent = !layer?.points?.length ? '无数据' :
      matchesFrame(layer) ? layer.points.length.toLocaleString() : '坐标系不符';
  }
  if (priorMap) $('priorStatus').textContent = matchesFrame(priorMap) ? `${priorMap.resolution_m} m/格` : '坐标系不符';
  if ($('trail').checked) line(history, '#7389ef', 2);
  if ($('global').checked && routeValid(data.global_route)) line(data.global_route.points, '#f2c14e', 3);
  if ($('local').checked && routeValid(data.trajectory)) line(data.trajectory.points, '#54d27c', 3);
  if (finite(data.state.position)) {
    const position = data.state.position, q = data.state.orientation;
    const [x, y] = screen(data.state.position);
    const angle=heading(data.state.orientation), p=data.state.position;
    const ahead=screen([p[0]+Math.cos(angle),p[1]+Math.sin(angle),p[2]]);
    ctx.save(); ctx.translate(x, y); ctx.rotate(Math.atan2(ahead[1]-y,ahead[0]-x));
    ctx.fillStyle = data.state.status === 1 ? '#38f5c7' : '#f59e0b';
    ctx.strokeStyle = '#0b1016';
    ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.moveTo(14, 0); ctx.lineTo(-9, -8); ctx.lineTo(-5, 0); ctx.lineTo(-9, 8); ctx.closePath(); ctx.fill(); ctx.stroke(); ctx.restore();
  }
  availableFrames().forEach(drawFrame);
  if (selectedGoal) {
    const p = [selectedGoal.x, selectedGoal.y, selectedGoal.z];
    const a = selectedGoal.yaw;
    line([p, [p[0]+.6*Math.cos(a),p[1]+.6*Math.sin(a),p[2]]], '#ff6da8', 4);
    const [x,y]=screen(p); ctx.strokeStyle='#ff6da8'; ctx.beginPath(); ctx.arc(x,y,8,0,2*Math.PI); ctx.stroke();
  }
  line(marks.map(p => [...p, 0]), '#f6dc8e');
  ctx.fillStyle = '#f6dc8e';
  for (const p of marks) { const [x, y] = screen(p); ctx.beginPath(); ctx.arc(x, y, 5, 0, 2 * Math.PI); ctx.fill(); }
}
function setConnection() {
  const age = data ? data.age_ms + performance.now() - receivedAt : Infinity;
  const inputAge = data ? data.state_age_ms + age : Infinity;
  const stale = age > 3000 || inputAge > 3000 || data?.stale;
  $('connection').textContent = paused ? '显示已暂停' : networkError || (stale ? '数据已过期' : `实时连接 · ${actualHz.toFixed(1)} Hz`);
  $('connection').classList.toggle('live', !paused && !networkError && !stale);
  $('age').textContent = data ? `${(Math.max(age, inputAge) / 1000).toFixed(1)} s${paused ? ' · 已冻结' : ''}` : '—';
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
  if (identity !== key) { history = []; layerHistory.clear(); marks = []; hasFit = false; lastSequence = ''; identity = key; selectedGoal=null; goalIdentity=''; pendingTask=''; setGoalPicking(false); $('measurement').textContent = '开启测距后在地图上选择两个点。'; }
  if (next.published_ms !== lastPublished) {
    rateCount++; lastPublished = next.published_ms;
  }
  const now = performance.now();
  if (now-rateStart >= 1000) { actualHz=rateCount*1000/(now-rateStart); rateCount=0; rateStart=now; }
  data = next; receivedAt = now;
  recordMapLayers(now);
  if (next.state.sequence !== lastSequence) {
    if (finite(next.state.position) && next.state.status === 1) history.push([...next.state.position]);
    if (history.length > 5000) history.shift();
    lastSequence = next.state.sequence;
  }
  $('empty').hidden = true;
  const s = next.state;
  const available=new Set(availableFrames().map(f=>f.name));
  for (const name of frameNames) {
    const control=$(`frame-${name}`);
    if (control) {control.disabled=!available.has(name);control.title=available.has(name)?'':'没有已标定的变换';}
  }
  $('localization').textContent = states[s.status] || '未知';
  $('position').textContent = finite(s.position) ? s.position.map(v => v.toFixed(2)).join(' / ') : '无效';
  $('yaw').textContent = (heading(s.orientation) * 180 / Math.PI).toFixed(1);
  $('speed').textContent = finite(s.velocity) ? Math.hypot(...s.velocity).toFixed(2) : '无效';
  $('session').textContent = s.session; $('sequence').textContent = s.sequence;
  $('frame').textContent = `参考系 ${frames[s.frame] || '未知'}`;
  $('planning').textContent = `${next.trajectory.recovering ? '低速脱困 · ' : ''}${plans[next.global_route.status] || '未知'} / ${plans[next.trajectory.status] || '未知'}`;
  $('mode').textContent = frames[s.frame] || '未知';
  const unavailable = goalUnavailableReason();
  if (unavailable) $('goalStatus').textContent = unavailable;
  else if (pendingTask && next.goal?.task_id === pendingTask) {
    const status = {accepted:'已接收',cancelled:'已取消并保持停车',expired:'目标已过期',rejected:'请求被拒绝',session_changed:'会话变化，已停车'}[next.goal.status] || next.goal.status;
    $('goalStatus').textContent = `任务 ${pendingTask} · ${status} · ${plans[next.trajectory.status] || '等待规划'}`;
  }
  if (!hasFit) fit();
  draw();
}
async function poll() {
  const started = performance.now();
  const controller = new AbortController();
  const timeout = setTimeout(() => controller.abort(), 2500);
  try {
    const response = await fetch('/api/snapshot', {cache: 'no-store', signal: controller.signal});
    const next = await response.json();
    if (!response.ok) throw new Error(next.error || '快照读取失败');
    networkError = '';
    if (!paused) update(next);
  } catch (error) { networkError = error.name === 'AbortError' ? '读取超时，请检查网络和导航进程' : error.message || '服务连接中断'; }
  finally { clearTimeout(timeout); }
  setConnection(); setTimeout(poll, Math.max(0, Number($('refresh').value || 50) - (performance.now()-started)));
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
  event.preventDefault(); const box = canvas.getBoundingClientRect(), x = event.clientX - box.left, y = event.clientY - box.top;
  const before = world(x, y); zoom = Math.max(.01, Math.min(2000, zoom * Math.exp(-event.deltaY * .001)));
  const after = world(x, y);
  if (!is3d()) { center[0] += before[0] - after[0]; center[1] += before[1] - after[1]; }
  follow = false; $('follow').setAttribute('aria-pressed', 'false'); draw();
}, {passive: false});
canvas.addEventListener('pointerdown', event => {
  const box=canvas.getBoundingClientRect();
  const start=world(event.clientX-box.left,event.clientY-box.top);
  drag = {x: event.clientX, y: event.clientY, center: [...center], start, azimuth, elevation:Number($('elevation').value || 45), pan:event.button===2 || event.shiftKey, moved: false};
  if (pickingGoal && !is3d() && data) {
    selectedGoal={x:start[0],y:start[1],z:finite(data.state.position)?data.state.position[2]:0,yaw:0};
    goalIdentity=identity; fillGoal(); draw();
  } canvas.setPointerCapture(event.pointerId);
});
canvas.addEventListener('pointermove', event => {
  const box = canvas.getBoundingClientRect(), p = world(event.clientX - box.left, event.clientY - box.top);
  $('coordinates').textContent = is3d() ? '三维轨道视图 · 选点请切换俯视' : `X ${p[0].toFixed(2)} / Y ${p[1].toFixed(2)} m`;
  if (drag && pickingGoal && !is3d() && selectedGoal) {
    const dx=p[0]-drag.start[0], dy=p[1]-drag.start[1];
    if (Math.hypot(dx,dy)>.01) selectedGoal.yaw=Math.atan2(dy,dx);
    fillGoal(); draw();
  } else if (drag && is3d()) {
    if (drag.pan) {
      const dx = -(event.clientX-drag.x)/zoom;
      const dy = (event.clientY-drag.y)/zoom/Math.sin(Number($('elevation').value)*Math.PI/180);
      center = [drag.center[0]+Math.cos(azimuth)*dx+Math.sin(azimuth)*dy,
        drag.center[1]-Math.sin(azimuth)*dx+Math.cos(azimuth)*dy];
      follow=false; $('follow').setAttribute('aria-pressed','false');
    } else {
      azimuth=drag.azimuth+(event.clientX-drag.x)*.008;
      $('elevation').value=Math.max(10,Math.min(85,drag.elevation+(event.clientY-drag.y)*.3));
    }
    draw();
  } else if (drag && !measuring) {
    follow = false; $('follow').setAttribute('aria-pressed', 'false');
    center = [drag.center[0] - (event.clientX - drag.x) / zoom, drag.center[1] + (event.clientY - drag.y) / zoom]; draw();
  }
});
canvas.addEventListener('pointerup', event => {
  if (drag && pickingGoal && selectedGoal && !is3d()) {
    setGoalPicking(false);
    $('goalStatus').textContent = `已选择目标 (${selectedGoal.x.toFixed(2)}, ${selectedGoal.y.toFixed(2)})，请点击发送目标。`;
  }
  if (drag && measuring && !is3d() && data && Math.hypot(event.clientX - drag.x, event.clientY - drag.y) < 6) {
    const box = canvas.getBoundingClientRect(); if (marks.length === 2) marks = [];
    marks.push(world(event.clientX - box.left, event.clientY - box.top));
    $('measurement').textContent = marks.length === 2 ? `距离 ${Math.hypot(marks[1][0] - marks[0][0], marks[1][1] - marks[0][1]).toFixed(3)} m` : '已选起点，请选择终点。'; draw();
  }
  drag = null;
});
canvas.addEventListener('pointercancel', () => { drag = null; });
$('fit').onclick = fit;
$('toggleSidebar').onclick = () => {
  const sidebar = $('debugSidebar'), hidden = !sidebar.hidden;
  sidebar.hidden = hidden;
  $('navigationLayout').classList.toggle('sidebar-collapsed', hidden);
  $('toggleSidebar').setAttribute('aria-expanded', String(!hidden));
  $('toggleSidebar').textContent = hidden ? '展开侧栏' : '收起侧栏';
};
$('mapDecay').onchange = () => {
  if (data) recordMapLayers(paused ? pausedAt : performance.now());
  draw();
};
$('follow').onclick = () => { follow = !follow; $('follow').setAttribute('aria-pressed', String(follow)); draw(); };
$('pause').onclick = () => { paused = !paused; pausedAt = performance.now(); $('pause').setAttribute('aria-pressed', String(paused)); $('pause').textContent = paused ? '恢复显示' : '暂停显示'; setConnection(); draw(); };
$('measure').onclick = () => { setGoalPicking(false); measuring = !measuring; $('measure').setAttribute('aria-pressed', String(measuring)); };
$('clear').onclick = () => { marks = []; $('measurement').textContent = '开启测距后在地图上选择两个点。'; draw(); };
for (const id of ['trail', 'global', 'local', 'grid']) $(id).onchange = draw;
for (const id of [...liveLayers.map(([id]) => id), 'prior']) {
  const control = $(id), storageKey = `pure-nav.map-layer.${id}`;
  try {
    const saved = sessionStorage.getItem(storageKey);
    if (saved !== null) control.checked = saved === 'true';
  } catch { /* 图层仍可在当前页面勾选。 */ }
  control.onchange = () => {
    try { sessionStorage.setItem(storageKey, String(control.checked)); } catch { /* 可选的页面间偏好。 */ }
    if (!hasFit) fit();
    draw();
  };
}
$('export').onclick = () => {
  if (!data) { $('measurement').textContent = '尚无快照可导出。'; return; }
  const url = URL.createObjectURL(new Blob([JSON.stringify(data, null, 2)], {type: 'application/json'}));
  const link = document.createElement('a'); link.href = url; link.download = `navigation-${data.state.sequence}.json`; link.click(); setTimeout(() => URL.revokeObjectURL(url), 1000);
};
setInterval(() => {
  setConnection();
  if (!paused && decayMs()) draw();
}, 250); poll();

function fillGoal() {
  for (const [id,key] of [['goalX','x'],['goalY','y'],['goalZ','z']]) $(id).value=selectedGoal[key].toFixed(3);
  $('goalYaw').value=(selectedGoal.yaw*180/Math.PI).toFixed(1);
}
function setGoalPicking(enabled) {
  pickingGoal = enabled;
  $('pickGoal').setAttribute('aria-pressed', String(enabled));
  $('pickGoal').textContent = enabled ? '正在选点 · 点击退出' : '选点 / 拖动设航向';
  canvas.classList.toggle('goal-picking', enabled);
  $('viewHint').textContent = enabled
    ? '选点模式 · 在地图上按下选择位置，拖动设置航向'
    : is3d() ? '三维视图 · 左键旋转 / 右键平移 / 滚轮缩放'
    : '俯视投影 · 单位 m · 滚轮缩放 / 拖动平移';
}
function startGoalPicking() {
  $('view').value = 'top';
  measuring = false; $('measure').setAttribute('aria-pressed', 'false');
  selectedGoal = null; goalIdentity = ''; pendingTask = '';
  setGoalPicking(true);
  $('goalStatus').textContent = '在地图上按下选择位置，拖动设置航向，松开后点击发送目标。';
  draw();
}
$('pickGoal').onclick = () => {
  if (pickingGoal) {
    setGoalPicking(false);
    $('goalStatus').textContent = '已退出选点模式。';
  } else startGoalPicking();
};
for (const id of ['goalX','goalY','goalZ','goalYaw']) $(id).oninput=()=>{
  selectedGoal={x:Number($('goalX').value),y:Number($('goalY').value),z:Number($('goalZ').value),yaw:Number($('goalYaw').value)*Math.PI/180};
  goalIdentity=identity; pendingTask=''; setGoalPicking(false);
  $('goalStatus').textContent='目标已更新，请点击发送目标。'; draw();
};
async function sendGoal(action) {
  const unavailable = goalUnavailableReason();
  if (unavailable) {
    $('goalStatus').textContent = `无法发送：${unavailable}`; return;
  }
  if (action==='go' && (!selectedGoal || goalIdentity !== identity)) {
    startGoalPicking(); return;
  }
  const target=action==='cancel'?{x:0,y:0,z:0,yaw:0}:selectedGoal;
  try {
    const response=await fetch('/api/goal',{method:'POST',headers:{'Content-Type':'application/json','X-Pure-Nav':'1'},
      body:JSON.stringify({...target,action,frame:data.state.frame,session:data.state.session}),signal:AbortSignal.timeout(3000)});
    const result=await response.json(); if (!response.ok) throw new Error(result.error || '请求失败');
    pendingTask=result.task_id; $('goalStatus').textContent=`任务 ${pendingTask} 已排队，等待导航进程接收。`;
  } catch(error) { $('goalStatus').textContent=`发送失败：${error.message}`; }
}
$('sendGoal').onclick=()=>sendGoal('go'); $('cancelGoal').onclick=()=>sendGoal('cancel');
async function sendMotion(mode) {
  const unavailable = goalUnavailableReason();
  if (unavailable) {
    $('goalStatus').textContent = `无法切换模式：${unavailable}`; return;
  }
  const rate = mode === 'spin' ? Number($('spinRate').value) : 0;
  if (mode === 'spin' && (!Number.isFinite(rate) || rate === 0)) {
    $('goalStatus').textContent = '小陀螺角速度必须为非零有限值。'; return;
  }
  try {
    const response=await fetch('/api/motion',{method:'POST',headers:{'Content-Type':'application/json','X-Pure-Nav':'1'},
      body:JSON.stringify({mode,spin_rate_rps:rate,frame:data.state.frame,session:data.state.session}),signal:AbortSignal.timeout(3000)});
    const result=await response.json(); if (!response.ok) throw new Error(result.error || '切换失败');
    $('goalStatus').textContent = mode === 'spin' ? `已切换至小陀螺模式（${rate.toFixed(1)} rad/s）。` : '已切换至常规导航模式。';
  } catch(error) { $('goalStatus').textContent=`模式切换失败：${error.message}`; }
}
if ($('modeNormal')) $('modeNormal').onclick=()=>sendMotion('normal');
if ($('modeSpin')) $('modeSpin').onclick=()=>sendMotion('spin');
$('view').onchange=()=>{setGoalPicking(false); measuring=false; $('measure').setAttribute('aria-pressed','false'); draw();};
$('elevation').oninput=draw;
$('pointSize').oninput=draw;
canvas.addEventListener('contextmenu', event => event.preventDefault());

// Keep every documented frame visible in the controls; missing transforms stay disabled.
if (typeof document.createElement === 'function') {
  for (const name of frameNames) {
    const label=document.createElement('label'), input=document.createElement('input');
    input.type='checkbox'; input.checked=true; input.id=`frame-${name}`;
    input.onchange=()=>{if(input.checked)frameVisible.add(name);else frameVisible.delete(name);draw();};
    label.append(input,document.createTextNode(` ${name}`)); $('frameLayers').append(label);
  }
  loadPrior();
}

// RViz-style keyboard shortcuts (ignored while editing inputs/selects).
if (typeof window !== 'undefined' && typeof window.addEventListener === 'function') {
  window.addEventListener('keydown', event => {
    const tag = event.target?.tagName;
    if (tag === 'INPUT' || tag === 'SELECT' || tag === 'TEXTAREA' || event.ctrlKey || event.metaKey || event.altKey) return;
    const key = event.key.toLowerCase();
    if (key === 'r') { fit(); draw(); }
    else if (key === 'f') { $('follow').click(); }
    else if (key === ' ') { event.preventDefault(); $('pause').click(); }
    else if (key === 'g') { $('pickGoal').click(); }
    else if (key === 'm') { $('measure').click(); }
    else if (key === 'v') {
      $('view').value = is3d() ? 'top' : '3d';
      $('view').onchange();
    } else if (key === 'escape') {
      if (pickingGoal) { setGoalPicking(false); $('goalStatus').textContent = '已退出选点模式。'; }
      if (measuring) { measuring = false; $('measure').setAttribute('aria-pressed', 'false'); }
      draw();
    }
  });
}
