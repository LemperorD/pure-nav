'use strict';
const el = id => document.getElementById(id);
let currentImage = null;
let current = null, paused = false, lastPublished = null, lastArrival = 0, hz = 0;
const fmt = (x, unit = '') => typeof x === 'number' && Number.isFinite(x) ? `${x.toFixed(2)}${unit}` : '—';
const degrees = x => typeof x === 'number' ? fmt(x * 180 / Math.PI, '°') : '—';
const state = x => ['不可用', '有效', '过期', '无效'][x] ?? String(x ?? '—');
function rows(id, items) {
  el(id).replaceChildren(...items.map(([key, value]) => {
    const row = document.createElement('div'), dt = document.createElement('dt'), dd = document.createElement('dd');
    dt.textContent = key; dd.textContent = value; row.append(dt, dd); return row;
  }));
}
function canvas(id) {
  const c = el(id), box = c.getBoundingClientRect(), ratio = window.devicePixelRatio || 1;
  c.width = Math.max(1, box.width * ratio); c.height = Math.max(1, box.height * ratio);
  const ctx = c.getContext('2d'); ctx.scale(ratio, ratio); ctx.clearRect(0, 0, box.width, box.height);
  ctx.font = '13px system-ui'; ctx.lineWidth = 1.5;
  return [ctx, box.width, box.height];
}
function draw() {
  if (!current) return;
  const d = current, image = d.image, p = d.prediction, s = d.solution, o = d.observer || {};
  const imageDim = !(image.width > 0 && image.height > 0) ? '等待相机帧'
    : (image.encoded_width && image.encoded_width !== image.width
        ? `${image.encoded_width} × ${image.encoded_height}（源 ${image.width} × ${image.height}）`
        : `${image.width} × ${image.height}`);
  rows('input', [['数据来源', d.source === 'simulation_gazebo_camera' ? '仿真 · Gazebo 真实相机' : d.source === 'simulation_virtual_camera' ? '仿真 · 理想虚拟相机' : '设备后端'], ['模式', ['整车','前哨站','小能量机关','大能量机关'][d.mode] ?? '未知'], ['图像', imageDim], ['相机标定', image.calibrated ? '已标定' : '未标定'], ['观察者 / 云台', `${state(o.status)} / ${state(o.gimbal_status)}`], ['会话 / 帧号', `${image.session} / ${image.sequence}`], ['采集年龄', fmt(d.state_age_ms, ' ms')], ['快照年龄', fmt(d.age_ms, ' ms')], ['检测耗时', fmt(d.detection_ms, ' ms')], ['处理耗时', fmt(d.processing_ms, ' ms')], ['雷达动态航迹', (d.lidar_obstacles || []).length]]);
  rows('tracking', [['状态', ['丢失','获取中','跟踪中','预测中'][p.tracking] ?? '未知'], ['目标 ID', p.track_id], ['置信度', fmt(p.confidence)], ['预测点数', p.points.length], ['雷达辅助保持', p.lidar_assisted ? '是' : '否'], ['有效期限 ns', p.valid_until_ns]]);
  rows('solution', [['解算状态', state(s.status)], ['控制模式', s.control_mode === 1 ? '速度环' : '位置环'], [d.source?.startsWith('simulation_') ? '反馈 Yaw / Pitch关节' : '反馈 Yaw / Pitch', `${degrees(o.yaw)} / ${degrees(o.pitch)}`], [d.source?.startsWith('simulation_') ? '指令 Yaw / 仰角' : '指令 Yaw / Pitch', `${degrees(s.yaw)} / ${degrees(s.pitch)}`], ['Yaw 角速度', fmt(s.yaw_rate, ' rad/s')], ['Pitch 角速度', fmt(s.pitch_rate, ' rad/s')], ['弹丸飞行时间', fmt(s.flight_time_s, ' s')], ['发射许可', s.fire_authorized ? '允许' : '禁止'], ['目标 ID', s.track_id]]);
  if (el('fireBadge')) {
    el('fireBadge').textContent = s.fire_authorized ? '发射许可：允许' : '发射许可：禁止';
    el('fireBadge').classList.toggle('ok', Boolean(s.fire_authorized));
    el('fireBadge').classList.toggle('warn', !s.fire_authorized);
  }
  if (typeof location !== 'undefined' && el('navLink')) {
    el('navLink').href = `${location.protocol}//${location.hostname}:8080`;
  }
  rows('detections', [['检测状态', state(d.detection_status)], ...d.detections.map((v,i) => [`#${i+1} ${v.kind === 1 ? '符' : '装甲'} 类别 ${v.class_id}`, `颜色 ${v.color_id} · ${fmt(v.confidence)}`])]);
  el('frame').textContent = `参考系 ${p.frame} · 会话 ${p.session}`;
  el('stats').textContent = `新帧 ${fmt(hz)} Hz · 发布 ${new Date(d.published_ms).toLocaleTimeString()}`;
  let [ctx,w,h] = canvas('detection');
  if (image.width > 0 && image.height > 0) {
    const scale = Math.min((w-40)/image.width,(h-40)/image.height), x=(w-image.width*scale)/2,y=(h-image.height*scale)/2;
    if (currentImage) ctx.drawImage(currentImage,x,y,image.width*scale,image.height*scale);
    else {ctx.fillStyle='#93a6be';ctx.fillText('等待相机帧',x+12,y+20);}
    ctx.strokeStyle='#35465f'; ctx.strokeRect(x,y,image.width*scale,image.height*scale);
    for (const det of d.detections) {
      if (!det.box.every(Number.isFinite)) continue;
      const [bx,by,bw,bh] = det.box;
      ctx.strokeStyle=det.kind === 1 ? '#eeaf53' : '#42e2c1'; ctx.fillStyle=ctx.strokeStyle;
      ctx.strokeRect(x+bx*scale,y+by*scale,bw*scale,bh*scale);
      ctx.fillText(`#${det.class_id} ${fmt(det.confidence)}`,x+bx*scale,y+by*scale-5);
      for (const point of det.keypoints || []) if(point.every(Number.isFinite)) {
        ctx.beginPath();ctx.arc(x+point[0]*scale,y+point[1]*scale,3,0,Math.PI*2);ctx.fill();
      }
    }
  } else {
    ctx.fillStyle='#93a6be';
    ctx.fillText('等待相机帧',24,30);
  }
  [ctx,w,h] = canvas('prediction');
  const points=p.points.filter(v => v.length === 3 && v.every(Number.isFinite));
  ctx.fillStyle='#93a6be';
  if (!points.length) {ctx.fillText('当前没有有效预测轨迹',24,30); return;}
  const xs=points.map(v=>v[0]), ys=points.map(v=>v[1]), minX=Math.min(...xs),maxX=Math.max(...xs),minY=Math.min(...ys),maxY=Math.max(...ys);
  const scale=Math.min((w-80)/Math.max(1,maxX-minX),(h-80)/Math.max(1,maxY-minY));
  const project=v=>[w/2+(v[0]-(minX+maxX)/2)*scale,h/2-(v[1]-(minY+maxY)/2)*scale];
  ctx.strokeStyle='#42e2c1';ctx.beginPath();points.forEach((v,i)=>{const [x,y]=project(v);i?ctx.lineTo(x,y):ctx.moveTo(x,y);});ctx.stroke();
  points.forEach((v,i)=>{const [x,y]=project(v);ctx.fillStyle=i===0?'#eeaf53':'#42e2c1';ctx.beginPath();ctx.arc(x,y,i===0?5:2,0,Math.PI*2);ctx.fill();});
  ctx.fillStyle='#93a6be';ctx.fillText(`首点 ${points[0].map(v=>fmt(v)).join(', ')} m · X→ Y↑ · ${fmt(100/scale)} m / 100px`,16,24);
}
el('pause').onclick = () => { paused=!paused;el('pause').textContent=paused?'继续显示':'暂停显示'; };
el('download').onclick = () => {if(!current)return;const url=URL.createObjectURL(new Blob([JSON.stringify(current,null,2)],{type:'application/json'}));const a=document.createElement('a');a.href=url;a.download='autoaim-snapshot.json';a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);};
window.addEventListener('resize',draw);
async function poll() {
  const started=performance.now();
  try {
    const response=await fetch('/api/snapshot',{signal:AbortSignal.timeout(2500)}), data=await response.json();
    if(!response.ok)throw new Error(data.error || `HTTP ${response.status}`);
    if(lastPublished!==data.published_ms){const now=performance.now();if(lastArrival)hz=1000/(now-lastArrival);lastArrival=now;lastPublished=data.published_ms;}
    if(data.stale)hz=0;
    el('connection').textContent=paused?'显示已暂停':data.stale?'数据已过期 · 保留最后一帧':'自瞄已连接';
    el('connection').className=!paused&&!data.stale?'live':'';
    if(!paused){
      let decoded = null;
      if (typeof data.image.data_url === 'string' && data.image.data_url.startsWith('data:image/jpeg;base64,')) {
        decoded = new Image(); decoded.src = data.image.data_url;
        try { await decoded.decode(); } catch (_) { decoded = null; }
      }
      // 图像解码完成后一起替换图像与检测，避免跨帧叠加。
      if (!paused) {current=data;currentImage=decoded;draw();}
    }
  } catch(error) {el('connection').textContent=`连接异常 · ${error.message}`;el('connection').className='';}
  setTimeout(poll,Math.max(0,Number(el('rate').value)-(performance.now()-started)));
}
poll();
