// Reproduce a fast snapshot response before the first ResizeObserver callback.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const path = require('node:path');
const elements = new Map();
const drawing = new Proxy({}, {get: () => () => {}});
const mapDraws = [];
const mapDrawing = new Proxy({
  clearRect() { mapDraws.length = 0; },
  fillRect() { mapDraws.push(this.fillStyle); },
}, {get: (target, key) => key in target ? target[key] : drawing[key]});
const layerSettings = new Map();
let now = 100;
let box = {width: 0, height: 0, left:0, top:0};
const handlers = new Map();
let resize;
function element(id) {
  if (!elements.has(id)) elements.set(id, {
    checked: true, textContent: '', hidden: false,
    classList: {toggle() {}}, setAttribute() {},
    setPointerCapture() {},
    addEventListener(event,handler) {handlers.set(id+':'+event,handler);},
    getContext: () => id === 'mapLayers' ? mapDrawing : drawing, getBoundingClientRect: () => box,
  });
  return elements.get(id);
}
const context = vm.createContext({
  document: {getElementById: element}, devicePixelRatio: 1, performance: {now: () => now},
  sessionStorage: {getItem: key => layerSettings.get(key) ?? null,
    setItem: (key, value) => layerSettings.set(key, value)},
  AbortController, AbortSignal, fetch: () => new Promise(() => {}),
  setTimeout: () => 1, clearTimeout() {}, setInterval() {},
  ResizeObserver: class {constructor(callback) {resize = callback;} observe() {}},
});
vm.runInContext(fs.readFileSync(path.join(__dirname, '../web/app.js'), 'utf8'), context);
const header = {session: '1', sequence: '1', frame: 1};
const snapshot = {state: {...header, position:[0,0,0], orientation:[0,0,0,1],
  velocity:[0,0,0], status:1}, map: {frame:1, points:[[-10,-5,0],[10,5,0]]},
  global_route:{status:0}, trajectory:{status:0}};
context.snapshot = snapshot;
vm.runInContext('update(snapshot)', context);
assert.equal(vm.runInContext('hasFit', context), false, 'zero-size canvas must defer auto-fit');
box = {width:800, height:500,left:0,top:0}; resize();
assert.equal(vm.runInContext('hasFit', context), true);
for (const p of snapshot.map.points) {
  context.pointToCheck = p;
  const [x,y] = vm.runInContext('screen(pointToCheck)', context);
  assert(x >= 40 && x <= 760 && y >= 40 && y <= 460, 'map points must fit inside visible viewport');
}
vm.runInContext('hasFit=false; snapshot.map.points=[]; update(snapshot)', context);
resize();
assert.equal(vm.runInContext('hasFit', context), false, 'empty startup snapshot must not consume auto-fit');
context.snapshot = {...snapshot, map:{frame:1, points:[[-10,-5,0],[10,5,0]]}};
vm.runInContext('update(snapshot)', context);
assert.equal(vm.runInContext('hasFit', context), true, 'first real map must trigger auto-fit');
console.log('Web client startup timing and map visibility passed');

// Layers render together, and toggling or losing one does not affect the others.
context.snapshot.occupancy = {frame:1, resolution_m:.2, points:[[0,0,1]]};
context.snapshot.surface = {frame:1, points:[null, [0,0,0]], types:[0, 2]};
context.snapshot.esdf = {frame:1, points:[[0,0,0]], distances_m:[1]};
vm.runInContext('update(snapshot)', context);
assert.equal(element('count').textContent, '4 个地图图层');
assert.deepEqual(mapDraws, ['#e9c75b', 'hsl(110 75% 55%)', '#7fa8cd', 'hsl(140.65 65% 59.4%)', 'hsl(140.65 65% 59.4%)']);
element('surface').checked = false;
element('surface').onchange();
assert.equal(layerSettings.get('pure-nav.map-layer.surface'), 'false');
assert.equal(element('count').textContent, '3 个地图图层');
assert.deepEqual(mapDraws, ['hsl(110 75% 55%)', '#7fa8cd', 'hsl(140.65 65% 59.4%)', 'hsl(140.65 65% 59.4%)']);
context.snapshot.esdf.frame = 2;
vm.runInContext('update(snapshot)', context);
assert.equal(element('esdfStatus').textContent, '坐标系不符');
assert.equal(element('count').textContent, '2 个地图图层');
element('toggleSidebar').onclick();
assert.equal(element('debugSidebar').hidden, true);
element('toggleSidebar').onclick();
assert.equal(element('debugSidebar').hidden, false);
element('mapDecay').value = '500';
vm.runInContext('snapshot.map.sequence="1"; snapshot.map.stamp_ns="10"; update(snapshot)', context);
now += 100;
vm.runInContext('update({...snapshot, map:{...snapshot.map, sequence:"2", stamp_ns:"20", points:[[1,2,0]]}})', context);
assert.match(element('count').textContent, /1 个历史图层帧/);
vm.runInContext('update(data)', context);
assert.match(element('count').textContent, /1 个历史图层帧/);
element('pause').onclick();
now += 501;
vm.runInContext('render()', context);
assert.match(element('count').textContent, /1 个历史图层帧/);
element('pause').onclick();
assert.doesNotMatch(element('count').textContent, /历史/);
vm.runInContext('update({...data, map:{...data.map, sequence:"3", stamp_ns:"30"}})', context);
assert.match(element('count').textContent, /1 个历史图层帧/);
vm.runInContext('update({...data, state:{...data.state, session:"2"}})', context);
assert.doesNotMatch(element('count').textContent, /历史/);
vm.runInContext('update(snapshot)', context);
element('mapDecay').value = '0';
element('mapDecay').onchange();
element('view').value = '3d'; element('elevation').value = '45';
assert.notEqual(vm.runInContext('screen([0,0,0])[1]',context),vm.runInContext('screen([0,0,1])[1]',context));
// The default 3D view must enter a usable picking mode with one click without forcing a view jump.
element('pickGoal').onclick();
assert.equal(element('view').value,'3d');
assert.equal(vm.runInContext('pickingGoal',context),true);
assert.match(element('pickGoal').textContent,/正在选点/);
assert.match(element('viewHint').textContent,/2D Nav Goal/);
// Dragging a goal in 3D or 2D changes heading, not the camera; the selected pose belongs
// to the current localization session and is cleared by a session change.
element('autoSendGoal').checked = false;
element('view').value='top';
vm.runInContext('pickingGoal=true; measuring=false',context);
const originalCenter=vm.runInContext('JSON.stringify(center)',context);
handlers.get('map:pointerdown')({clientX:400,clientY:250,pointerId:1,button:0});
handlers.get('map:pointermove')({clientX:460,clientY:250,pointerId:1,button:0});
handlers.get('map:pointerup')({clientX:460,clientY:250,pointerId:1,button:0});
assert.equal(vm.runInContext('selectedGoal.yaw',context),0);
assert.equal(vm.runInContext('pickingGoal',context),false);
assert.match(element('goalStatus').textContent,/已选择目标/);
assert.equal(vm.runInContext('JSON.stringify(center)',context),originalCenter);
assert.equal(vm.runInContext('goalIdentity',context),'1/1');
// Dynamic obstacles and M-Detector foreground layers render and update telemetry cleanly.
context.snapshot.dynamic_obstacles = [{id: 7, position: [2, 1, 0], velocity: [0.8, 0, 0], radius_m: 0.35, source: 'hybrid'}];
context.snapshot.m_detector_points = {frame: 1, points: [[2, 1, 0.3]]};
context.snapshot.events = [{timestamp_ms: 1735230000000, level: 'INFO', component: 'planner', message: 'global route ready'}];
vm.runInContext('update(snapshot)', context);
assert.equal(element('obstaclesStatus').textContent, '1 航迹');
assert.equal(element('mdetectorStatus').textContent, '1');
assert.equal(element('headerObstacles').textContent, '动态障碍 1');
let submitted;
context.fetch=async(url,options)=>{submitted={url,options};return {ok:true,json:async()=>({task_id:'123'})};};
async function goalRequests() {
  vm.runInContext('data.accepts_goals=true;data.age_ms=0;data.state_age_ms=0;networkError=""',context);
  await vm.runInContext('sendGoal("go")',context);
  assert.equal(submitted.url,'/api/goal');
  assert.equal(submitted.options.headers['X-Pure-Nav'],'1');
  assert.equal(JSON.parse(submitted.options.body).session,'1');
  assert.equal(vm.runInContext('pendingTask',context),'123');
  await vm.runInContext('sendGoal("cancel")',context);
  assert.equal(JSON.parse(submitted.options.body).action,'cancel');
  submitted=null;
  vm.runInContext('paused=true',context);
  await vm.runInContext('sendGoal("go")',context);
  assert.equal(submitted,null,'paused display cannot submit navigation goals');
  vm.runInContext('paused=false;data.goal={status:"stopped"};data.accepts_goals=false;data.state.status=3;update(data)',context);
  assert.match(element('goalStatus').textContent,/已停止/);
  assert.doesNotMatch(element('goalStatus').textContent,/web_goals/);
  await vm.runInContext('sendGoal("go")',context);
  assert.equal(submitted,null,'stopped simulation cannot submit navigation goals');
  assert.match(element('goalStatus').textContent,/已停止/);
  vm.runInContext('data.goal={};data.accepts_goals=true;data.state.status=1;data.stale=true;update(data)',context);
  assert.match(element('goalStatus').textContent,/已过期/);
  await vm.runInContext('sendGoal("go")',context);
  assert.equal(submitted,null,'stale snapshots cannot submit navigation goals');
  vm.runInContext('data.stale=false;data.accepts_goals=false;update(data)',context);
  assert.match(element('goalStatus').textContent,/只读模式/);
  vm.runInContext('data.accepts_goals=true;data.state.status=1;data.goal={task_id:"123",status:"accepted"};selectedGoal=null;pendingTask="123"',context);
  element('view').value='3d';
  await vm.runInContext('sendGoal("go")',context);
  assert.equal(submitted,null,'sending without a point must enter picking, not submit a default coordinate');
  assert.equal(element('view').value,'3d');
  assert.equal(vm.runInContext('pickingGoal',context),true);
  const instructions=element('goalStatus').textContent;
  vm.runInContext('update(data)',context);
  assert.equal(element('goalStatus').textContent,instructions,'live task status must not erase picking instructions');
  vm.runInContext('snapshot.state.session="2";update(snapshot)',context);
  assert.equal(vm.runInContext('selectedGoal',context),null);
  assert.equal(vm.runInContext('pickingGoal',context),false);
  console.log('3D occupancy, drag heading, goal/cancel requests and session reset passed');
}
goalRequests().catch(error=>{console.error(error);process.exitCode=1;});
