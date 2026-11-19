// Reproduce a fast snapshot response before the first ResizeObserver callback.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const path = require('node:path');
const elements = new Map();
const drawing = new Proxy({}, {get: () => () => {}});
let box = {width: 0, height: 0};
let resize;
function element(id) {
  if (!elements.has(id)) elements.set(id, {
    checked: true, textContent: '', hidden: false,
    classList: {toggle() {}}, setAttribute() {}, addEventListener() {},
    getContext: () => drawing, getBoundingClientRect: () => box,
  });
  return elements.get(id);
}
const context = vm.createContext({
  document: {getElementById: element}, devicePixelRatio: 1, performance,
  AbortController, fetch: () => new Promise(() => {}),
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
box = {width:800, height:500}; resize();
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
