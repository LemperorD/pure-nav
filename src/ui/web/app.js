'use strict';
const $ = id => document.getElementById(id);
const canvas = $('map'), ctx = canvas.getContext('2d');
const frames = ['未知', 'Map', 'Odom', 'Base', 'Lidar', 'Camera', 'Gimbal'];
const states = ['初始化', '正常跟踪', '定位退化', '定位丢失'];
const plans = ['未就绪', '可用', '已到达', '不可达', '不安全'];
let data = null, paused = false, follow = false, measuring = false;
let center = [0, 0], zoom = 30, width = 0, height = 0, hasFit = false;
let history = [], identity = '', lastSequence = '', marks = [], drag = null;
let receivedAt = 0, networkError = '等待导航数据';
const finite = p => Array.isArray(p) && p.length >= 3 && p.every(Number.isFinite);
const screen = p => [width / 2 + (p[0] - center[0]) * zoom, height / 2 - (p[1] - center[1]) * zoom];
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
  let points = data.map.frame === data.state.frame ? data.map.points.filter(finite) : [];
  if (!points.length) return; // 等地图真正到来再进行首次自动适配。
  if (finite(data.state.position)) points.push(data.state.position);
  if (!points.length) return;
  let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
  for (const p of points) { minX = Math.min(minX, p[0]); maxX = Math.max(maxX, p[0]); minY = Math.min(minY, p[1]); maxY = Math.max(maxY, p[1]); }
  center = [(minX + maxX) / 2, (minY + maxY) / 2];
  zoom = Math.max(.01, Math.min(2000, (width - 100) / Math.max(2, maxX - minX), (height - 100) / Math.max(2, maxY - minY)));
  hasFit = true; draw();
}
function draw() {
  ctx.clearRect(0, 0, width, height);
  if (follow && data && finite(data.state.position)) center = data.state.position.slice(0, 2);
  const step = 10 ** Math.ceil(Math.log10(65 / zoom));
  if ($('grid').checked) {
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
  $('scale').textContent = `网格 ${step.toPrecision(1)} m`;
  if (!data) return;
  if ($('points').checked && data.map.frame === data.state.frame) {
    ctx.fillStyle = '#5c86b7';
    for (const p of data.map.points) { if (finite(p)) { const [x, y] = screen(p); ctx.fillRect(x, y, 2, 2); } }
  }
  if ($('trail').checked) line(history, '#7389ef', 2);
  if ($('global').checked && routeValid(data.global_route)) line(data.global_route.points, '#eeaf53', 3);
  if ($('local').checked && routeValid(data.trajectory)) line(data.trajectory.points, '#42e2c1', 3);
  if (finite(data.state.position)) {
    const [x, y] = screen(data.state.position);
    ctx.save(); ctx.translate(x, y); ctx.rotate(-heading(data.state.orientation));
    ctx.fillStyle = data.state.status === 1 ? '#58f1cb' : '#f0a15b';
    ctx.beginPath(); ctx.moveTo(13, 0); ctx.lineTo(-9, -8); ctx.lineTo(-5, 0); ctx.lineTo(-9, 8); ctx.closePath(); ctx.fill(); ctx.restore();
  }
  line(marks.map(p => [...p, 0]), '#f6dc8e');
  ctx.fillStyle = '#f6dc8e';
  for (const p of marks) { const [x, y] = screen(p); ctx.beginPath(); ctx.arc(x, y, 5, 0, 2 * Math.PI); ctx.fill(); }
}
function setConnection() {
  const age = data ? data.age_ms + performance.now() - receivedAt : Infinity;
  const inputAge = data ? data.state_age_ms + age : Infinity;
  const stale = age > 3000 || inputAge > 3000 || data?.stale;
  $('connection').textContent = paused ? '显示已暂停' : networkError || (stale ? '数据已过期' : '实时连接 · 5 Hz');
  $('connection').classList.toggle('live', !paused && !networkError && !stale);
  $('age').textContent = data ? `${(Math.max(age, inputAge) / 1000).toFixed(1)} s${paused ? ' · 已冻结' : ''}` : '—';
}
function update(next) {
  const key = `${next.state.session}/${next.state.frame}`;
  if (identity !== key) { history = []; marks = []; hasFit = false; lastSequence = ''; identity = key; $('measurement').textContent = '开启测距后在地图上选择两个点。'; }
  data = next; receivedAt = performance.now();
  if (next.state.sequence !== lastSequence) {
    if (finite(next.state.position) && next.state.status === 1) history.push([...next.state.position]);
    if (history.length > 5000) history.shift();
    lastSequence = next.state.sequence;
  }
  $('empty').hidden = true;
  const s = next.state;
  $('localization').textContent = states[s.status] || '未知';
  $('position').textContent = finite(s.position) ? s.position.map(v => v.toFixed(2)).join(' / ') : '无效';
  $('yaw').textContent = (heading(s.orientation) * 180 / Math.PI).toFixed(1);
  $('speed').textContent = finite(s.velocity) ? Math.hypot(...s.velocity).toFixed(2) : '无效';
  $('session').textContent = s.session; $('sequence').textContent = s.sequence;
  $('frame').textContent = `参考系 ${frames[s.frame] || '未知'}`;
  $('count').textContent = `${next.map.points.length.toLocaleString()} 个地图点${next.map.frame !== s.frame ? ' · 坐标系不匹配，已隐藏' : ''}`;
  $('planning').textContent = `${plans[next.global_route.status] || '未知'} / ${plans[next.trajectory.status] || '未知'}`;
  $('mode').textContent = frames[s.frame] || '未知';
  if (!hasFit) fit(); else draw();
}
async function poll() {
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
  setConnection(); setTimeout(poll, 200);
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
  const after = world(x, y); center[0] += before[0] - after[0]; center[1] += before[1] - after[1];
  follow = false; $('follow').setAttribute('aria-pressed', 'false'); draw();
}, {passive: false});
canvas.addEventListener('pointerdown', event => {
  drag = {x: event.clientX, y: event.clientY, center: [...center]}; canvas.setPointerCapture(event.pointerId);
});
canvas.addEventListener('pointermove', event => {
  const box = canvas.getBoundingClientRect(), p = world(event.clientX - box.left, event.clientY - box.top);
  $('coordinates').textContent = `X ${p[0].toFixed(2)} / Y ${p[1].toFixed(2)} m`;
  if (drag && !measuring) {
    follow = false; $('follow').setAttribute('aria-pressed', 'false');
    center = [drag.center[0] - (event.clientX - drag.x) / zoom, drag.center[1] + (event.clientY - drag.y) / zoom]; draw();
  }
});
canvas.addEventListener('pointerup', event => {
  if (drag && measuring && data && Math.hypot(event.clientX - drag.x, event.clientY - drag.y) < 6) {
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
$('measure').onclick = () => { measuring = !measuring; $('measure').setAttribute('aria-pressed', String(measuring)); };
$('clear').onclick = () => { marks = []; $('measurement').textContent = '开启测距后在地图上选择两个点。'; draw(); };
for (const id of ['points', 'trail', 'global', 'local', 'grid']) $(id).onchange = draw;
$('export').onclick = () => {
  if (!data) { $('measurement').textContent = '尚无快照可导出。'; return; }
  const url = URL.createObjectURL(new Blob([JSON.stringify(data, null, 2)], {type: 'application/json'}));
  const link = document.createElement('a'); link.href = url; link.download = `navigation-${data.state.sequence}.json`; link.click(); setTimeout(() => URL.revokeObjectURL(url), 1000);
};
setInterval(setConnection, 500); poll();
