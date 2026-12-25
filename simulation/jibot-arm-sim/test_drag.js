/* 模拟真实拖拽交互序列，验证“松手后再拖”不会假死。
 * 复刻 app.js 的平滑与锚点逻辑，逐步驱动，检查每轮是否真的响应鼠标。 */
'use strict';

const fs = require('fs');
const path = require('path');
const vm = require('vm');

let pass = 0, fail = 0;
function ok(name, cond, extra) {
  if (cond) { pass++; console.log('  \u2713 ' + name); }
  else { fail++; console.log('  \u2717 ' + name + (extra ? '  -> ' + extra : '')); }
}

/* --- 最小 DOM 桩 --- */
const ctx2d = new Proxy({
  canvas: { width: 860, height: 700 },
  createLinearGradient() { return { addColorStop() {} }; },
  measureText() { return { width: 10 }; }
}, {
  get(t, k) { if (k in t) return t[k]; return function () {}; },
  set(t, k, v) { t[k] = v; return true; }
});
function makeEl(tag) {
  const el = {
    tagName: (tag || 'div').toUpperCase(),
    style: { setProperty() {} }, dataset: {}, className: '', innerHTML: '',
    textContent: '', children: [], value: '', checked: false, files: null,
    /* canvas 桩必须带 width/height，否则 computeView 拿不到尺寸会退化成兜底值，
     * 与真实页面行为不一致，测试就失去意义 */
    width: 860, height: 700,
    classList: { add() {}, remove() {}, toggle() {}, contains() { return false; } },
    appendChild(c) { this.children.push(c); return c; },
    addEventListener() {}, removeEventListener() {},
    querySelector() { return makeEl(); }, querySelectorAll() { return []; },
    setPointerCapture() {}, releasePointerCapture() {},
    getBoundingClientRect() { return { left: 0, top: 0, width: 860, height: 700 }; },
    getContext() { return ctx2d; }
  };
  return el;
}

const els = {};
const rafQueue = [];
const sandbox = {
  console, Math, JSON, parseInt, parseFloat, isNaN, Date,
  document: {
    getElementById(id) { return els[id] || (els[id] = makeEl()); },
    createElement() { return makeEl(); },
    body: makeEl(),
    addEventListener() {}
  },
  localStorage: { getItem() { return null; }, setItem() {}, removeItem() {} },
  performance: { now: () => Date.now() },
  requestAnimationFrame(fn) { rafQueue.push(fn); return rafQueue.length; },
  cancelAnimationFrame() {},
  setTimeout, clearTimeout,
  Blob: function () {}, FileReader: function () {},
  URL: { createObjectURL() { return 'x'; }, revokeObjectURL() {} }
};
sandbox.window = sandbox;
sandbox.global = sandbox;

const ctxVm = vm.createContext(sandbox);
['kinematics.js', 'storage.js', 'render.js', 'app.js'].forEach(f => {
  vm.runInContext(fs.readFileSync(path.join(__dirname, 'js', f), 'utf8'), ctxVm, { filename: f });
});

const Kin = sandbox.Kin;
const View = sandbox.View;
const Sim = sandbox.Sim;

/* 手动冲刷 rAF 队列：模拟浏览器逐帧回调 */
function flushFrames(n) {
  let alive = 0;
  for (let i = 0; i < n; i++) {
    const batch = rafQueue.splice(0, rafQueue.length);
    if (!batch.length) break;
    alive = batch.length;
    batch.forEach(fn => fn(Date.now()));
  }
  return alive;
}

console.log('\n[1] 初始状态');
ok('Sim 就绪', !!Sim);
const CV = { width: 860, height: 700 };

console.log('\n[2] 第一轮：按下 → 拖动 → 松手');
{
  Sim.state.pose = [0, 20, -40, 0, 0, 0];
  if (sandbox.__syncSmoothToPose) sandbox.__syncSmoothToPose();
  Sim.syncAll();
  const kp0 = View.keyPoints(Sim.state.pose, CV);
  const before = Sim.state.pose[2];
  // 按住肘心右侧 15px（模拟“点圆圈边缘”）
  Sim.__testPointerDown(2, { x: kp0.elbow.x + 15, y: kp0.elbow.y + 5 });
  /* 按下瞬间是同步完成的，帧还没跑，此时角度必须与按下前完全一致。
   * 跑帧之后会被阻尼带向目标，所以“零跳变”只能在 flush 之前断言。 */
  const afterDown = Sim.state.pose[2];
  ok('按下瞬间角度零跳变（' + before.toFixed(2) + ' → ' + afterDown.toFixed(2) + '）',
    Math.abs(afterDown - before) < 1e-6);

  flushFrames(3);
  const afterFrames = Sim.state.pose[2];
  ok('阻尼开始追随目标（3 帧后 Δ=' + (afterFrames - before).toFixed(2) + '°）',
    Math.abs(afterFrames - before) > 0.1);

  // 拖动一段距离
  Sim.__testPointerMove({ x: kp0.elbow.x + 15 + 120, y: kp0.elbow.y + 5 - 80 });
  flushFrames(120);
  const afterMove = Sim.state.pose[2];
  ok('拖动后角度确实改变（Δ=' + (afterMove - before).toFixed(2) + '°）',
    Math.abs(afterMove - before) > 5);

  Sim.__testPointerUp();
  flushFrames(30);
  const afterUp = Sim.state.pose[2];
  ok('松手后角度保持（未回弹）', Math.abs(afterUp - afterMove) < 0.5);
}

console.log('\n[3] 第二轮：松手后再次按下并拖动（关键回归）');
{
  const kp1 = View.keyPoints(Sim.state.pose, CV);
  const before = Sim.state.pose[2];
  Sim.__testPointerDown(2, { x: kp1.elbow.x + 10, y: kp1.elbow.y });
  const afterDown = Sim.state.pose[2];
  ok('再次按下瞬间零跳变（' + before.toFixed(2) + ' → ' + afterDown.toFixed(2) + '）',
    Math.abs(afterDown - before) < 1e-6);

  Sim.__testPointerMove({ x: kp1.elbow.x + 10 - 100, y: kp1.elbow.y + 90 });
  flushFrames(150);
  const afterMove = Sim.state.pose[2];
  ok('再次拖动生效（Δ=' + (afterMove - afterDown).toFixed(2) + '°）',
    Math.abs(afterMove - afterDown) > 5);
  Sim.__testPointerUp();
  flushFrames(30);
}

console.log('\n[4] 连续五轮快速开关，不应出现假死');
{
  let allMoved = true;
  const deltas = [];
  for (let round = 0; round < 5; round++) {
    const kp = View.keyPoints(Sim.state.pose, CV);
    const b0 = Sim.state.pose[2];
    Sim.__testPointerDown(2, { x: kp.elbow.x + 8, y: kp.elbow.y + 8 });
    flushFrames(2);
    Sim.__testPointerMove({ x: kp.elbow.x + 40 + round * 15, y: kp.elbow.y - 60 - round * 10 });
    flushFrames(80);
    const b1 = Sim.state.pose[2];
    deltas.push(+(b1 - b0).toFixed(2));
    if (Math.abs(b1 - b0) < 0.5) allMoved = false;
    Sim.__testPointerUp();
    flushFrames(20);
  }
  ok('五轮增量：' + deltas.join(' / '), allMoved);
}

console.log('\n[5] J1 / 末端 / 夹爪同样可反复拖动');
{
  ['1', 'tip', '5'].forEach(kindRaw => {
    const kind = kindRaw === '1' ? 1 : (kindRaw === '5' ? 5 : 'tip');
    const kp = View.keyPoints(Sim.state.pose, CV);
    const b0 = Sim.state.pose.slice();
    const startPt = kind === 'tip' ? kp.wrist : (kind === 5 ? kp.wrist : kp.shoulder);
    Sim.__testPointerDown(kind, { x: startPt.x + 6, y: startPt.y + 6 });
    flushFrames(2);
    Sim.__testPointerMove({ x: startPt.x + 90, y: startPt.y - 70 });
    flushFrames(120);
    const b1 = Sim.state.pose.slice();
    const changed = b1.some((v, i) => Math.abs(v - b0[i]) > 1);
    ok(kindRaw === 'tip' ? '末端 IK 可拖动' : ('通道 ' + kindRaw + ' 可拖动'), changed,
      '变化 ' + b0.map((v, i) => (b1[i] - v).toFixed(1)).join(','));
    Sim.__testPointerUp();
    flushFrames(20);
  });
}

console.log('\n[6] J1 / J2 拖动行为一致（同一套口径）');
{
  /* J3 没有独立手柄，点击腕点由末端 IK 接管，故这里只对比 J1/J2。
   * 两者回转中心不同（肩/肘），但代码路径必须完全一致，故断言也一致。 */
  [1, 2].forEach(function (kind) {
    const kp = View.keyPoints(Sim.state.pose, CV);
    const center = kind === 1 ? kp.shoulder : kp.elbow;
    const before = Sim.state.pose[kind];

    Sim.__testPointerDown(kind, { x: center.x + 12, y: center.y + 8 });
    ok('J' + kind + ' 按下瞬间零跳变（' + before.toFixed(2) + ' → ' + Sim.state.pose[kind].toFixed(2) + '）',
      Math.abs(Sim.state.pose[kind] - before) < 1e-6);

    Sim.__testPointerMove({ x: center.x + 110, y: center.y - 90 });
    flushFrames(150);
    const afterMove = Sim.state.pose[kind];
    ok('J' + kind + ' 拖动生效（Δ=' + (afterMove - before).toFixed(2) + '°）',
      Math.abs(afterMove - before) > 3);

    const kp2 = View.keyPoints(Sim.state.pose, CV);
    const center2 = kind === 1 ? kp2.shoulder : kp2.elbow;
    Sim.__testPointerUp();
    flushFrames(30);
    const afterUp = Sim.state.pose[kind];
    ok('J' + kind + ' 松手不回弹', Math.abs(afterUp - afterMove) < 0.5);

    Sim.__testPointerDown(kind, { x: center2.x + 10, y: center2.y });
    Sim.__testPointerMove({ x: center2.x - 100, y: center2.y + 80 });
    flushFrames(150);
    ok('J' + kind + ' 松手后可再次拖动（Δ=' + (Sim.state.pose[kind] - afterUp).toFixed(2) + '°）',
      Math.abs(Sim.state.pose[kind] - afterUp) > 3);
    Sim.__testPointerUp();
    flushFrames(30);
  });
}

console.log('\n[7] 点击腕点走末端 IK，不误动无关通道');
{
  const kp = View.keyPoints(Sim.state.pose, CV);
  const before = Sim.state.pose.slice();
  Sim.__testPointerDown('tip', { x: kp.wrist.x + 8, y: kp.wrist.y + 6 });
  Sim.__testPointerMove({ x: kp.wrist.x + 90, y: kp.wrist.y - 70 });
  flushFrames(150);
  const after = Sim.state.pose.slice();
  const moved12 = Math.abs(after[1] - before[1]) > 1 || Math.abs(after[2] - before[2]) > 1;
  const untouched = [0, 3, 4, 5].every(function (i) { return Math.abs(after[i] - before[i]) < 1e-6; });
  ok('末端 IK 驱动 J1/J2', moved12);
  ok('J0/J3/J4/J5 未被误动', untouched,
    '变化 ' + before.map(function (v, i) { return (after[i] - v).toFixed(2); }).join(','));
  Sim.__testPointerUp();
  flushFrames(30);
}

console.log('\n============================');
console.log('通过 ' + pass + ' · 失败 ' + fail);
process.exit(fail ? 1 : 0);
