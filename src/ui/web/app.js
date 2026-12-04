'use strict';
const $ = id => document.getElementById(id);
const canvas = $('map'), ctx = canvas.getContext('2d');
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
const selectedLayer = () => ({occupancy:data?.occupancy,surface:data?.surface,esdf:data?.esdf}[$('mapType').value] || ($('mapType').value === 'points' || !$('mapType').value ? data?.map : null));
function priorPoint(x,y) {
  const [ox,oy,a]=priorMap.origin, r=priorMap.resolution_m;
  return [ox+r*(Math.cos(a)*x-Math.sin(a)*y),oy+r*(Math.sin(a)*x+Math.cos(a)*y),0];
}
function drawPrior() {
  if (!priorMap || !priorImage || !$('prior').checked || data?.state.frame!==priorMap.frame) return;
  const a=screen(priorPoint(0,priorMap.height)), b=screen(priorPoint(priorMap.width,priorMap.height)), c=screen(priorPoint(0,0));
  ctx.save(); ctx.globalAlpha=.48;
  ctx.transform((b[0]-a[0])/priorMap.width,(b[1]-a[1])/priorMap.width,
    (c[0]-a[0])/priorMap.height,(c[1]-a[1])/priorMap.height,a[0],a[1]);
  ctx.drawImage(priorImage,0,0,priorMap.width,priorMap.height); ctx.restore();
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
    if (!response.ok || value.unavailable) { $('priorStatus').textContent='未配置先验二维地图'; return; }
    const decoded=new Image(); decoded.src=value.data_url; await decoded.decode();
    priorMap=value; priorImage=decoded;
    $('priorStatus').textContent=`先验 ${value.name} · ${value.resolution_m} m/格 · 仅作参考，规划使用实时地形`;
    draw();
  } catch { $('priorStatus').textContent='先验地图读取失败'; }
}

function drawVoxel(p, size) {
  const h = size / 2;
  const corners = [];
  for (let z = -1; z <= 1; z += 2) for (let y = -1; y <= 1; y += 2) for (let x = -1; x <= 1; x += 2)
    corners.push([p[0] + h*x, p[1] + h*y, p[2] + h*z]);
  const faces = [[0,1,3,2],[4,6,7,5],[0,4,5,1],[2,3,7,6],[0,2,6,4],[1,5,7,3]];
  const sorted = faces.map((face, i) => ({face, i, depth: face.reduce((n,k) => n + project(corners[k])[2], 0)})).sort((a,b) => a.depth-b.depth);
  for (const {face, i} of sorted) {
    ctx.fillStyle = ['#284d67','#67a6b8','#386e8a','#457c92','#325b7c','#578eac'][i];
    ctx.beginPath(); face.forEach((k,j) => {const [x,y]=screen(corners[k]); if (!j) ctx.moveTo(x,y); else ctx.lineTo(x,y);}); ctx.closePath(); ctx.fill();
  }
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
  let points = selectedLayer()?.frame === data.state.frame ? selectedLayer().points.filter(finite) : [];
  if (!points.length) return; // 等地图真正到来再进行首次自动适配。
  if (finite(data.state.position)) points.push(data.state.position);
  if (!points.length) return;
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
  if (follow && data && finite(data.state.position)) center = data.state.position.slice(0, 2);
  const step = 10 ** Math.ceil(Math.log10(65 / zoom));
  if ($('grid').checked && !is3d()) {
    ctx.strokeStyle = '#1a283d'; ctx.lineWidth = 1; ctx.beginPath();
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
      line([[x,center[1]-span/2,z],[x,center[1]+span/2,z]], '#263447', 1);
    for (let y = Math.ceil((center[1]-span/2)/step)*step; y <= center[1]+span/2; y += step)
      line([[center[0]-span/2,y,z],[center[0]+span/2,y,z]], '#263447', 1);
  }
  if (!data) return;
  drawPrior();
  const layer = selectedLayer();
  const gpu = scene?.draw(layer, {width,height,dpr:devicePixelRatio || 1,
    center:[...center,data.state.position?.[2] || 0],zoom,azimuth,
    elevation:Number($('elevation').value || 45)*Math.PI/180,top:!is3d(),
    visible:$('points').checked && layer?.frame === data.state.frame && !['surface','esdf'].includes($('mapType').value),
    voxel:$('mapType').value === 'occupancy',pointSize:Number($('pointSize').value || 3)});
  $('renderStats').textContent = `${gpu && !['surface','esdf'].includes($('mapType').value) ? 'WebGL' : 'Canvas'} · ${actualHz.toFixed(1)} Hz 数据`;

  if ((!gpu || ['surface','esdf'].includes($('mapType').value)) && $('points').checked && layer?.frame === data.state.frame) {
    ctx.fillStyle = '#5c86b7';
    const points = layer.points.filter(finite);
    if (is3d()) points.sort((a,b) => project(a)[2] - project(b)[2]);
    for (const [index,p] of points.entries()) {
      if ($('mapType').value === 'surface') ctx.fillStyle=['#283343','#58b883','#e9c75b','#f1944c','#f15972','#e33f5c','#53dfdc','#a577cc','#8594a8'][layer.types[index]] || '#283343';
      if ($('mapType').value === 'esdf') {
        const distance=layer.distances_m[index];
        ctx.fillStyle=`hsl(${Math.min(1,Math.max(0,distance)/2)*220} 75% 55%)`;
      }
      const [x,y] = screen(p);
      if (x < -50 || x > width+50 || y < -50 || y > height+50) continue;
      if ($('mapType').value === 'occupancy' && is3d() && layer.resolution_m > 0) drawVoxel(p, layer.resolution_m);
      else {const size = ['occupancy','surface','esdf'].includes($('mapType').value) ? Math.max(2, (layer.resolution_m || .2)*zoom) : 2; ctx.fillRect(x-size/2,y-size/2,size,size);}
    }
  }
  if ($('trail').checked) line(history, '#7389ef', 2);
  if ($('global').checked && routeValid(data.global_route)) line(data.global_route.points, '#eeaf53', 3);
  if ($('local').checked && routeValid(data.trajectory)) line(data.trajectory.points, '#42e2c1', 3);
  if (finite(data.state.position)) {
    const position = data.state.position, q = data.state.orientation;
    const [x, y] = screen(data.state.position);
    const angle=heading(data.state.orientation), p=data.state.position;
    const ahead=screen([p[0]+Math.cos(angle),p[1]+Math.sin(angle),p[2]]);
    ctx.save(); ctx.translate(x, y); ctx.rotate(Math.atan2(ahead[1]-y,ahead[0]-x));
    ctx.fillStyle = data.state.status === 1 ? '#58f1cb' : '#f0a15b';
    ctx.beginPath(); ctx.moveTo(13, 0); ctx.lineTo(-9, -8); ctx.lineTo(-5, 0); ctx.lineTo(-9, 8); ctx.closePath(); ctx.fill(); ctx.restore();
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
  if (identity !== key) { history = []; marks = []; hasFit = false; lastSequence = ''; identity = key; selectedGoal=null; goalIdentity=''; pendingTask=''; setGoalPicking(false); $('measurement').textContent = '开启测距后在地图上选择两个点。'; }
  if (next.published_ms !== lastPublished) {
    rateCount++; lastPublished = next.published_ms;
  }
  const now = performance.now();
  if (now-rateStart >= 1000) { actualHz=rateCount*1000/(now-rateStart); rateCount=0; rateStart=now; }
  data = next; receivedAt = now;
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
  $('count').textContent = `${next.map.points.length.toLocaleString()} 个地图点${next.map.frame !== s.frame ? ' · 坐标系不匹配，已隐藏' : ''}`;
  $('planning').textContent = `${next.trajectory.recovering ? '低速脱困 · ' : ''}${plans[next.global_route.status] || '未知'} / ${plans[next.trajectory.status] || '未知'}`;
  $('mode').textContent = frames[s.frame] || '未知';
  const layer = selectedLayer();
  $('count').textContent = `${(layer?.points?.length || 0).toLocaleString()} ${({occupancy:'个占据体素',surface:'个地形采样格',esdf:'个距离采样点'})[$('mapType').value] || '个地图点'}${layer?.frame !== s.frame ? ' · 无匹配地图' : ''}`;
  const unavailable = goalUnavailableReason();
  if (unavailable) $('goalStatus').textContent = unavailable;
  else if (pendingTask && next.goal?.task_id === pendingTask) {
    const status = {accepted:'已接收',cancelled:'已取消并保持停车',expired:'目标已过期',rejected:'请求被拒绝',session_changed:'会话变化，已停车'}[next.goal.status] || next.goal.status;
    $('goalStatus').textContent = `任务 ${pendingTask} · ${status} · ${plans[next.trajectory.status] || '等待规划'}`;
  }
  if (!hasFit) fit(); else draw();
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
  width = box.width; height = box.height; canvas.width = width * dpr; canvas.height = height * dpr;
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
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
$('follow').onclick = () => { follow = !follow; $('follow').setAttribute('aria-pressed', String(follow)); draw(); };
$('pause').onclick = () => { paused = !paused; $('pause').setAttribute('aria-pressed', String(paused)); $('pause').textContent = paused ? '恢复显示' : '暂停显示'; setConnection(); };
$('measure').onclick = () => { setGoalPicking(false); measuring = !measuring; $('measure').setAttribute('aria-pressed', String(measuring)); };
$('clear').onclick = () => { marks = []; $('measurement').textContent = '开启测距后在地图上选择两个点。'; draw(); };
for (const id of ['points', 'trail', 'global', 'local', 'grid','prior']) $(id).onchange = draw;
$('export').onclick = () => {
  if (!data) { $('measurement').textContent = '尚无快照可导出。'; return; }
  const url = URL.createObjectURL(new Blob([JSON.stringify(data, null, 2)], {type: 'application/json'}));
  const link = document.createElement('a'); link.href = url; link.download = `navigation-${data.state.sequence}.json`; link.click(); setTimeout(() => URL.revokeObjectURL(url), 1000);
};
setInterval(setConnection, 500); poll();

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
$('view').onchange=()=>{setGoalPicking(false); measuring=false; $('measure').setAttribute('aria-pressed','false'); draw();};
$('mapType').onchange=()=>{hasFit=false; fit(); draw();};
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
