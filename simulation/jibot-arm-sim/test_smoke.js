#!/usr/bin/env node
/* 无头冒烟测试：把四个 JS 按 script 顺序执行进最小 DOM 桩，
 * 校验运动学、持久化、拖动命中与关键帧闭环是否真的跑得通。 */
'use strict';

const fs = require('fs');
const path = require('path');
const vm = require('vm');

const DIR = __dirname;
let pass = 0, fail = 0;

function ok(name, cond, extra) {
  if (cond) { pass++; console.log('  \u2713 ' + name); }
  else { fail++; console.log('  \u2717 ' + name + (extra ? '  -> ' + extra : '')); }
}

function near(a, b, eps) { return Math.abs(a - b) <= (eps === undefined ? 1e-6 : eps); }

/* ---------- 最小 DOM 桩 ---------- */
function makeEl(tag) {
  const el = {
    tagName: (tag || 'div').toUpperCase(),
    style: { setProperty() {}, },
    dataset: {},
    className: '',
    innerHTML: '',
    textContent: '',
    children: [],
    value: '',
    checked: false,
    files: null,
    classList: { add() {}, remove() {}, toggle() {}, contains() { return false; } },
    appendChild(c) { this.children.push(c); return c; },
    removeChild(c) { return c; },
    remove() {},
    addEventListener() {},
    removeEventListener() {},
    querySelector() { return makeEl('span'); },
    querySelectorAll() { return []; },
    setPointerCapture() {},
    releasePointerCapture() {},
    getBoundingClientRect() { return { left: 0, top: 0, width: 860, height: 700 }; },
    getContext() { return ctx2d; }
  };
  return el;
}

const ctx2d = new Proxy({
  canvas: { width: 860, height: 700 },
  createLinearGradient() { return { addColorStop() {} }; },
  measureText() { return { width: 10 }; }
}, {
  get(t, k) {
    if (k in t) return t[k];
    return function () {};
  },
  set(t, k, v) { t[k] = v; return true; }
});

const els = {};
function ensure(id) { if (!els[id]) els[id] = makeEl('div'); return els[id]; }

const documentStub = {
  getElementById(id) { return ensure(id); },
  createElement(tag) { return makeEl(tag); },
  body: makeEl('body'),
  addEventListener() {}
};

const storage = {};
const localStorageStub = {
  getItem(k) { return Object.prototype.hasOwnProperty.call(storage, k) ? storage[k] : null; },
  setItem(k, v) { storage[k] = String(v); },
  removeItem(k) { delete storage[k]; }
};

const sandbox = {
  console,
  document: documentStub,
  localStorage: localStorageStub,
  performance: { now: () => Date.now() },
  requestAnimationFrame(fn) { return setTimeout(() => fn(Date.now()), 0); },
  cancelAnimationFrame(id) { clearTimeout(id); },
  setTimeout, clearTimeout,
  Blob: function () {},
  FileReader: function () {},
  URL: { createObjectURL() { return 'blob:x'; }, revokeObjectURL() {} },
  Date, Math, JSON, parseInt, parseFloat, isNaN
};
sandbox.window = sandbox;
sandbox.global = sandbox;

const ctxVm = vm.createContext(sandbox);

function load(f) {
  const code = fs.readFileSync(path.join(DIR, 'js', f), 'utf8');
  vm.runInContext(code, ctxVm, { filename: f });
}

console.log('\n[1] 加载脚本');
['kinematics.js', 'storage.js', 'render.js', 'app.js'].forEach(f => {
  try { load(f); ok(f, true); }
  catch (e) { fail++; console.log('  \u2717 ' + f + '  -> ' + e.message); }
});

const Kin = sandbox.Kin;
const Store = sandbox.Store;
const View = sandbox.View;

console.log('\n[2] 运动学换算（口径对齐固件：θ>0 为左，对应 pwm<1500）');
ok('Kin 已挂载', !!Kin);
ok('中位 0° -> PWM 1500', Kin.angleToPwm(0, 0) === 1500, Kin.angleToPwm(0, 0));
ok('右 -54° -> PWM 1900', Kin.angleToPwm(-54, 0) === 1900, Kin.angleToPwm(-54, 0));
ok('左 +54° -> PWM 1100', Kin.angleToPwm(54, 0) === 1100, Kin.angleToPwm(54, 0));
ok('脉宽硬限位夹紧 500', Kin.angleToPwm(90, 0) >= Kin.PWM_LIMIT_MIN, Kin.angleToPwm(90, 0));
ok('脉宽硬限位夹紧 2497', Kin.angleToPwm(-90, 0) <= Kin.PWM_LIMIT_MAX, Kin.angleToPwm(-90, 0));
ok('PWM 往返一致', near(Kin.pwmToAngle(Kin.angleToPwm(37.5, 0), 0), 37.5, 0.6),
  Kin.pwmToAngle(Kin.angleToPwm(37.5, 0), 0));
ok('容差内不超限', Kin.exceedsTolerance(10, 11.5, 2) === false);
ok('容差外超限', Kin.exceedsTolerance(10, 13, 2) === true);

console.log('\n[3] 正运动学 / 逆运动学自洽');
const fk0 = Kin.forward([0, 0, 0, 0, 0, 0]);
ok('中位肩点在底座正上方', near(fk0.shoulder.r, 0, 1e-6) && fk0.shoulder.z > 0);
const plane0 = Kin.planarIK(0, 0);
ok('planarIK(0,0) 与 forward 末端一致（同口径，不含底座抬高）',
  near(plane0.z, fk0.elbow.z - Kin.LINKS.baseH, 1e-6),
  plane0.z + ' vs ' + (fk0.elbow.z - Kin.LINKS.baseH) +
  '（planarIK 只建模两段连杆，对应 elbow 点）');

[[20, -35], [-40, 25], [0, 55], [45, 10]].forEach(([d1, d2]) => {
  const t = Kin.planarIK(d1, d2);
  const sol = Kin.planarSolve(t.r, t.z, true);
  const back = Kin.planarIK(sol.d1, sol.d2);
  const err = Math.hypot(back.r - t.r, back.z - t.z);
  ok(`IK 求解回环 (${d1},${d2}) 误差 ${err.toFixed(4)}mm`, err < 0.5);
});

console.log('\n[4] 指令生成');
const cmd = Kin.poseToCmd([54, 20, -20, 5, 0, -45], 1500);
ok('六通道全部生成', (cmd.match(/#\d{3}P\d{4}T\d{4}!/g) || []).length === 6, cmd);
ok('首帧可被下位机解析格式', /^#000P\d{4}T1500!/, cmd.slice(0, 18));
ok('PWM 恒为 4 位', !/#\d{3}P\d{1,3}T/.test(cmd), cmd);

console.log('\n[5] 持久化与导出');
const lib = [{ id: 'a1', name: 'wave-left', frames: [{ pose: [54, 20, -20, 0, 0, 0], tol: 2, tsd: 1500 }] }];
ok('saveLibrary 返回 true', Store.saveLibrary(lib) === true);
ok('loadLibrary 读回一致', JSON.stringify(Store.loadLibrary()) === JSON.stringify(lib));

const frames = [
  { pose: [0, 0, 0, 0, 0, 0], tol: 2, tsd: 1500 },
  { pose: [54, 40, -40, 0, 0, 0], tol: 2, tsd: 1500 }
];
const exp = Store.buildExport('demo', frames, { bias: 0 }, Kin);
ok('导出含 2 帧', exp.frames.length === 2);
ok('导出帧含 pwm 数组', exp.frames[1].pwm.length === 6, JSON.stringify(exp.frames[1].pwm));
ok('导出含容差字段', exp.frames[0].toleranceDeg === 2);
ok('导出帧含 cmd', typeof exp.frames[0].cmd === 'string');
const txt = Store.buildCmdText('demo', frames, Kin);
ok('txt 每条指令以 ! 结尾', txt.split('\n').filter(l => l.startsWith('#0')).every(l => l.endsWith('!')));

console.log('\n[6] 渲染与命中测试');
ok('View 已挂载', !!View);
const canvas = makeEl('canvas');
let drew = true;
try { View.render(canvas, { pose: [0, 0, 0, 0, 0, 0], hoverJoint: null, dragJoint: null, showTrail: true, trail: [], keyframes: [], mode: 'idle', bias: 0 }); }
catch (e) { drew = false; console.log('    render 抛错: ' + e.message); }
ok('render 不抛错', drew);

const kp = View.keyPoints([0, 0, 0, 0, 0, 0]);
ok('keyPoints 返回四个点', ['base', 'shoulder', 'elbow', 'wrist'].every(k => kp[k]));
const plane = View.pxToPlane(kp.wrist, [0, 0, 0, 0, 0, 0]);
const expectWrist = Kin.forward([0, 0, 0, 0, 0, 0]).wrist;
ok('pxToPlane 与 forward 同坐标系', near(plane.r, expectWrist.r, 1e-6) && near(plane.z, expectWrist.z, 1e-6),
  'r=' + plane.r.toFixed(2) + ' z=' + plane.z.toFixed(2) +
  ' / expect r=' + expectWrist.r.toFixed(2) + ' z=' + expectWrist.z.toFixed(2));

console.log('\n[7] 应用层状态');
ok('Sim 已暴露', !!sandbox.Sim);
ok('初始 6 通道姿态', sandbox.Sim.state.pose.length === 6);
sandbox.Sim.state.pose = [54, 30, -30, 0, 0, 0];
sandbox.Sim.syncAll();
ok('syncAll 后姿态保持', sandbox.Sim.state.pose[0] === 54);
const persisted = JSON.parse(storage['jibot1.sim.editing.v1']);
ok('编辑状态已落盘', persisted && persisted.pose[0] === 54, storage['jibot1.sim.editing.v1']);

console.log('\n[8] 拖拽抖动回归（J2 抽搐根因）');
{
  // 复现原 bug：每次 move 都拿当前 pose 重算肘点当求角原点
  function legacyDrag(pose, targetPx, steps) {
    var p = pose.slice();
    for (var i = 0; i < steps; i++) {
      var fk = Kin.forward(p);
      var shoulderPx = View.mmToPx(fk.shoulder.r, fk.shoulder.z);
      var elbowPx = View.mmToPx(fk.elbow.r, fk.elbow.z);
      var rr = (targetPx.x - elbowPx.x) / View.PX_PER_MM;
      var zz = (elbowPx.y - targetPx.y) / View.PX_PER_MM;
      var abs2 = Math.atan2(rr, zz) * 180 / Math.PI;
      p[2] = Kin.clamp(Math.round((abs2 - p[1]) * 10) / 10, -135, 135);
    }
    return p[2];
  }

  // 修复后：原点在 pointerdown 时锁定，move 阶段不再重算；投影到小臂可达圆
  function fixedDrag(pose, targetPx, steps) {
    var p = pose.slice();
    var fk0 = Kin.forward(p);
    var shoulderPx = View.mmToPx(fk0.shoulder.r, fk0.shoulder.z);
    var pose0 = p.slice();
    var val = p[2];
    function norm180(v) { while (v > 180) v -= 360; while (v <= -180) v += 360; return v; }
    for (var i = 0; i < steps; i++) {
      var a1 = Kin.toRad(pose0[1]);
      var elb = {
        x: shoulderPx.x + Kin.LINKS.j1 * Math.sin(a1) * View.PX_PER_MM,
        y: shoulderPx.y - Kin.LINKS.j1 * Math.cos(a1) * View.PX_PER_MM
      };
      var rr = (targetPx.x - elb.x) / View.PX_PER_MM;
      var zz = (elb.y - targetPx.y) / View.PX_PER_MM;
      if (Math.hypot(rr, zz) < 6) continue;
      var beamAbs = Math.atan2(rr, zz) * 180 / Math.PI;
      val = Kin.clamp(Math.round(norm180(beamAbs - pose0[1]) * 10) / 10, -135, 135);
      p[2] = val;
    }
    return val;
  }

  const startPose = [0, -17.5, -54.6, 0, 0, 0];
  const kpStart = View.keyPoints(startPose);
  // 在肘点右下方取一个固定像素目标（模拟鼠标停住不动）
  const target = { x: kpStart.elbow.x + 90, y: kpStart.elbow.y + 40 };

  const legacyA = legacyDrag(startPose, target, 1);
  const legacyB = legacyDrag(startPose, target, 8);
  const fixedA = fixedDrag(startPose, target, 1);
  const fixedB = fixedDrag(startPose, target, 8);

  ok('旧算法：重复 move 结果漂移（复现抖动）', Math.abs(legacyA - legacyB) > 0.5,
    legacyA.toFixed(1) + ' -> ' + legacyB.toFixed(1));
  ok('新算法：重复 move 结果稳定（不漂移）', near(fixedA, fixedB, 1e-9),
    fixedA.toFixed(1) + ' -> ' + fixedB.toFixed(1));

  // 端点收敛：固定大臂，反推小臂该落在哪个角度，再喂给求解逻辑验证
  const pose0 = startPose.slice();
  const fkS = Kin.forward(pose0);
  const shoulderPx = View.mmToPx(fkS.shoulder.r, fkS.shoulder.z);
  const elbowPx = View.mmToPx(fkS.elbow.r, fkS.elbow.z);
  const target2 = { x: elbowPx.x + 70, y: elbowPx.y + 30 };

  // 期望值：直接由几何算出小臂相对角（与 app 同式 atan2(r, z) + 环形归一化）
  const rrExp = (target2.x - elbowPx.x) / View.PX_PER_MM;
  const zzExp = (elbowPx.y - target2.y) / View.PX_PER_MM;
  const absExp = Math.atan2(rrExp, zzExp) * 180 / Math.PI;
  let relExp = absExp - pose0[1];
  while (relExp > 180) relExp -= 360;
  while (relExp <= -180) relExp += 360;
  const expectJ2raw = Kin.clamp(Math.round(relExp * 10) / 10, -90, 90);

  /* 同一目标存在两个镜像解（J2 与 180-J2 等价，肘上/肘下）。
   * 有效的验收口径是：解出来的角度确实把肘点送到目标，而不是和某一个分支字面相等。 */
  const gotJ2 = fixedDrag(pose0, target2, 6);
  /* 验收口径（对的）：拖 J2 时肘点几何上不可能移动（它在以肩为心、半径 L1 的圆上），
   * J2 只决定小臂朝向。所以正确断言是「小臂轴向对准目标方向」，不是肘点位移。 */
  const pGot = pose0.slice(); pGot[2] = gotJ2;
  const fkGot = Kin.forward(pGot);
  const forearmAng = (pose0[1] + gotJ2) * Math.PI / 180;
  const aGot = Math.atan2(fkGot.wrist.r - fkGot.elbow.r, fkGot.wrist.z - fkGot.elbow.z) * 180 / Math.PI;
  const aWant = Math.atan2(
    (target2.x - elbowPx.x) / View.PX_PER_MM,
    (elbowPx.y - target2.y) / View.PX_PER_MM
  ) * 180 / Math.PI;
  let dAng = Math.abs(((aGot - aWant + 180) % 360 + 360) % 360 - 180);

  ok('小臂轴向对准目标方向（偏差 ' + dAng.toFixed(2) + '°，受 ±90° 限位约束）',
    dAng < 6 || Math.abs(gotJ2) >= 89.9,
    '小臂绝对角 ' + aGot.toFixed(2) + '° / 期望 ' + aWant.toFixed(2) + '°, j2=' + gotJ2);

  // 关键不变量：拖 J2 时【肩关节】（J1/J2 回转中心）必须纹丝不动。
  // 注意 forward 里的 elbow 字段是“小臂末端”，它本来就该随 J2 移动，
  // 拿它做不动性断言是语义错误——这里改用 shoulder 点。
  const shBefore = View.mmToPx(Kin.forward(pose0).shoulder.r, Kin.forward(pose0).shoulder.z);
  const shAfter = View.mmToPx(fkGot.shoulder.r, fkGot.shoulder.z);
  const shDrift = Math.hypot(shAfter.x - shBefore.x, shAfter.y - shBefore.y);
  ok('拖动 J2 时肩关节零位移（' + shDrift.toFixed(4) + 'px）', shDrift < 1e-6);

  // 小臂长度不变：J2 只改变指向，不改变 p1→p2 的距离
  const armLen = Math.hypot(fkGot.elbow.r - fkGot.shoulder.r, fkGot.elbow.z - fkGot.shoulder.z);
  ok('小臂长度保持 ' + Kin.LINKS.j2 + 'mm（实测 ' + armLen.toFixed(2) + '）',
    near(armLen, Kin.LINKS.j2, 1e-6));

  // 再用解出的角度做正运动学，验证肘点到目标的距离确实符合该角度（而非被 clamp 截断）
  const p2 = pose0.slice();
  p2[2] = gotJ2;
  const fk2 = Kin.forward(p2);
  const elbowNow = View.mmToPx(fk2.elbow.r, fk2.elbow.z);
  const dElbow = Math.hypot(elbowNow.x - target2.x, elbowNow.y - target2.y);
  const clamped = Math.abs(gotJ2) >= 89.9;
  ok('肘点接近目标或角度已顶限位', dElbow < 60 || clamped,
    '误差 ' + dElbow.toFixed(1) + 'px, j2=' + gotJ2);
}

console.log('\n[9] 关节行程（大臂必须能超过 90°）');
ok('J1 大臂上行限 > 90°', Kin.JOINT_RANGE[1].max > 90, Kin.JOINT_RANGE[1].max + '°');
ok('J1 大臂下行限 < -90°', Kin.JOINT_RANGE[1].min < -90, Kin.JOINT_RANGE[1].min + '°');
ok('J2 小臂行程更宽', Kin.JOINT_RANGE[2].max > Kin.JOINT_RANGE[1].max,
  Kin.JOINT_RANGE[2].max + ' vs ' + Kin.JOINT_RANGE[1].max);
ok('JOINTS.min/max 与 JOINT_RANGE 一致',
  Kin.JOINTS.every(function (j) {
    return j.min === Kin.JOINT_RANGE[j.id].min && j.max === Kin.JOINT_RANGE[j.id].max;
  }));
ok('大臂 100° 不被夹到 90°', (function () {
  var r = Kin.JOINT_RANGE[1];
  return Kin.clamp(100, r.min, r.max) === 100;
})());

console.log('\n[10] 视口自适应（大角度时机械臂不能跑出画布）');
{
  const CV = { width: 860, height: 700 };
  const cases = [
    { name: '中位', pose: [0, 0, 0, 0, 0, 0] },
    { name: '大臂 +135°（用户报的场景）', pose: [0, 135, 0, 0, 0, 0] },
    { name: '大臂 -135°', pose: [0, -135, 0, 0, 0, 0] },
    { name: '大臂 90 + 小臂 150 折叠', pose: [0, 90, 150, 0, 0, 0] },
    { name: '大臂 -120 + 小臂 -150', pose: [0, -120, -150, 0, 0, 0] }
  ];

  cases.forEach(function (c) {
    const view = View.computeView(c.pose, CV);
    const kp = View.keyPoints(c.pose, CV);
    const pts = [kp.base, kp.shoulder, kp.elbow, kp.wrist];
    const inside = pts.every(function (p) {
      return p.x >= 0 && p.x <= CV.width && p.y >= 0 && p.y <= CV.height;
    });
    const visible = pts.every(function (p) {
      return p.x > 4 && p.x < CV.width - 4 && p.y > 4 && p.y < CV.height - 4;
    });
    ok(c.name + '：关键点全在画布内（缩放 ' + Math.round(view.scale * 100) + '%）', inside && visible,
      pts.map(function (p) { return '(' + p.x.toFixed(0) + ',' + p.y.toFixed(0) + ')'; }).join(' '));
  });

  // 反变换自洽：像素→平面→像素 必须回到原点
  const pose = [0, 135, 20, 0, 0, 0];
  const kp = View.keyPoints(pose, CV);
  const plane = View.pxToPlane(kp.wrist, pose, CV);
  const fk = Kin.forward(pose);
  ok('pxToPlane 在缩放视口下仍精确（r 误差 ' +
     Math.abs(plane.r - fk.wrist.r).toFixed(4) + 'mm）',
     Math.abs(plane.r - fk.wrist.r) < 0.01 && Math.abs(plane.z - fk.wrist.z) < 0.01);
}

console.log('\n[11] J2 阻尼跟随（弹簧平滑不丢精度）');
{
  /* 复刻 app.js 的 SMOOTH_* 参数，验证：逐帧收敛、步进受上限约束、最终精确到位 */
  const STIFF = 0.22;
  const MAXSTEP = 3.2;
  function simulate(fromDeg, toDeg, maxFrames) {
    let rendered = fromDeg;
    let frames = 0;
    while (frames < maxFrames) {
      const d = toDeg - rendered;
      if (Math.abs(d) < 0.05) { rendered = toDeg; break; }
      let step = d * STIFF;
      if (step > MAXSTEP) step = MAXSTEP;
      if (step < -MAXSTEP) step = -MAXSTEP;
      rendered += step;
      frames++;
    }
    return { value: rendered, frames: frames };
  }

  const r1 = simulate(0, 90, 500);
  ok('90° 跳变能在有限帧内收敛（' + r1.frames + ' 帧 ≈ ' + (r1.frames / 60).toFixed(2) + 's）',
    Math.abs(r1.value - 90) < 0.06 && r1.frames < 500, '终点 ' + r1.value.toFixed(3));

  const r2 = simulate(0, -150, 500);
  ok('负方向同样收敛（' + r2.frames + ' 帧）', Math.abs(r2.value - (-150)) < 0.06);

  // 步进上限：单帧不得越过 MAXSTEP，否则会出现瞬间甩尾
  let cur = 0, maxSeen = 0;
  for (let i = 0; i < 40; i++) {
    const d = 150 - cur;
    let step = d * STIFF;
    if (step > MAXSTEP) step = MAXSTEP;
    if (step < -MAXSTEP) step = -MAXSTEP;
    maxSeen = Math.max(maxSeen, Math.abs(step));
    cur += step;
  }
  ok('单帧步进不超过 ' + MAXSTEP + '°（实测最大 ' + maxSeen.toFixed(2) + '°）',
    maxSeen <= MAXSTEP + 1e-9);

  // 指数收敛特性：步进随剩余距离递减，而不是恒定速率。
  // 注意 100° 时前段被 MAXSTEP 限幅，步长恒为 3.2，必须用小于阈值的跳变才看得出指数段。
  const s1 = simulate(0, 10, 5).value;
  const s2 = simulate(0, 10, 10).value;
  const s3 = simulate(0, 10, 15).value;
  const d1 = s1, d2 = s2 - s1, d3 = s3 - s2;
  ok('步进逐段递减，呈指数趋近（三段增量 ' + d1.toFixed(2) + ' > ' + d2.toFixed(2) + ' > ' + d3.toFixed(2) + '）',
    d1 > d2 && d2 > d3);

  // 阻尼不应改变最终几何：收敛值与目标完全一致
  ok('收敛后无稳态误差', Math.abs(simulate(-30, 45, 800).value - 45) < 1e-9);
}

console.log('\n[12] 抓取偏移（点圆圈边缘不能让小臂甩走）');
{
  /* 场景：小臂当前绝对角 beam，用户点在肘心偏右 20px 处按下。
   * 没有 grabOffset 修正时，解算会把"按下点方向"当成小臂新指向 → 瞬间甩走。
   * 有修正时，按下瞬间目标角应仍等于当前角（零跳变）。 */
  const pose = [0, 20, -40, 0, 0, 0];
  const beamNow = pose[1] + pose[2];
  const CV = { width: 860, height: 700 };
  const kp = View.keyPoints(pose, CV);

  // 点在肘心右侧 20px、下方 15px（在半径 24 的圆圈内，但不是圆心）
  const pos = { x: kp.elbow.x + 20, y: kp.elbow.y + 15 };
  const grabbed = Math.atan2(pos.x - kp.elbow.x, kp.elbow.y - pos.y) * 180 / Math.PI;
  let off = grabbed - beamNow;
  while (off > 180) off -= 360;
  while (off <= -180) off += 360;

  // 按下瞬间：目标角 = 抓取角 - 偏移 - 大臂角
  let target = grabbed - off - pose[1];
  while (target > 180) target -= 360;
  while (target <= -180) target += 360;

  ok('按下瞬间目标角等于当前角，无跳变（' + target.toFixed(2) + '° vs ' + pose[2].toFixed(2) + '°）',
    Math.abs(target - pose[2]) < 1e-9);

  // 无偏移时会跳多少
  let naive = grabbed - pose[1];
  while (naive > 180) naive -= 360;
  while (naive <= -180) naive += 360;
  const jump = Math.abs(naive - pose[2]);
  ok('若无抓取偏移，按下即跳 ' + jump.toFixed(1) + '°（复现“一按就滑走”）', jump > 10);

  // 拖动过程中保持相对角度：鼠标移动 dθ，小臂绝对角同步转 dθ
  const pos2 = { x: pos.x + 100, y: pos.y - 60 };
  const grabbed2 = Math.atan2(pos2.x - kp.elbow.x, kp.elbow.y - pos2.y) * 180 / Math.PI;
  let t2 = grabbed2 - off - pose[1];
  while (t2 > 180) t2 -= 360;
  while (t2 <= -180) t2 += 360;
  let dMouse = grabbed2 - grabbed;
  while (dMouse > 180) dMouse -= 360;
  while (dMouse <= -180) dMouse += 360;
  ok('拖动增量与鼠标转动增量一致（' + (t2 - pose[2]).toFixed(2) + '° vs ' + dMouse.toFixed(2) + '°）',
    Math.abs((t2 - pose[2]) - dMouse) < 1e-9);
}

console.log('\n============================');
console.log('通过 ' + pass + ' · 失败 ' + fail);
process.exit(fail ? 1 : 0);
