/* Jibot1-32 平面运动学 + 角度↔脉宽换算
 * 平面模型：底座转角是第三维（用纵向椭圆示意），俯仰链取 r-z 平面。
 * 角度口径：关节角为“与竖直方向的夹角”，正负号由 sign 决定（可现场标定）。
 */
(function (global) {
  'use strict';

  var PWM_CENTER = 1500;
  var PWM_LIMIT_MIN = 500;
  var PWM_LIMIT_MAX = 2497;
  /* 源码里的换算基准：pwm 变化 2000us 对应 270°。
   * 注意这只是 z_kinematics.c 的换算常数，不是机构真实行程——
   * 真行程由舵机规格 + 脉宽硬限位共同决定，见下面 JOINT_RANGE。 */
  var NOMINAL_RANGE = 270;

  /* 各关节真实可用角度范围（度）。
   * 依据：PWM 硬限位 clamp 在 500~2490（duoji_inc_handle），
   * 用 270°/2000us 反算 = ±54°/±45% 量程，但机械臂实际舵机多为 180° 规格，
   * 且用户实测 J1 大臂可弯超过 90°。故按通道分别给范围，不搞一刀切。
   * 该表是"仿真可用行程"，不等于舵机物理极限；实测后可直接改这里。 */
  var JOINT_RANGE = {
    0: { min: -135, max: 135 },    // 底座旋转：带减速/大行程齿轮的常见配置
    1: { min: -135, max: 135 },    // 大臂：用户实测可超 90°，180° 舵机满行程
    2: { min: -150, max: 150 },    // 小臂：折叠行程更大
    3: { min: -120, max: 120 },    // 腕部俯仰
    4: { min: -180, max: 180 },    // 腕部旋转：连续/半连续
    5: { min: -60, max: 60 }       // 夹爪开合：机械限位窄
  };

  // 连杆长度参考 setup_kinematics(110, 105, 75, 190)
  var LINKS = {
    j1: 210,          // 大臂（视觉拉长，便于观察）
    j2: 178,          // 小臂
    wrist: 90,        // 腕到夹爪根部
    baseH: 34         // 底座相对地面的抬高
  };

  // 关节定义顺序即渲染顺序，id 与下位机通道号一一对应；
  // min/max 直接取 JOINT_RANGE，避免两处硬编码漂移
  var JOINTS = [
    { id: 0, key: 'base',   name: '底座旋转', short: 'J0', color: '#58a6ff', min: JOINT_RANGE[0].min, max: JOINT_RANGE[0].max },
    { id: 1, key: 'shoulder', name: '大臂（肩）', short: 'J1', color: '#3fb950', min: JOINT_RANGE[1].min, max: JOINT_RANGE[1].max },
    { id: 2, key: 'elbow',  name: '小臂（肘）', short: 'J2', color: '#d29922', min: JOINT_RANGE[2].min, max: JOINT_RANGE[2].max },
    { id: 3, key: 'wrist',  name: '腕部俯仰', short: 'J3', color: '#bc8cff', min: JOINT_RANGE[3].min, max: JOINT_RANGE[3].max },
    { id: 4, key: 'roll',   name: '腕部旋转', short: 'J4', color: '#ff9f43', min: JOINT_RANGE[4].min, max: JOINT_RANGE[4].max },
    { id: 5, key: 'grip',   name: '夹爪开合', short: 'J5', color: '#f85149', min: JOINT_RANGE[5].min, max: JOINT_RANGE[5].max }
  ];

  // 符号标定：实测某个通道 / 与预期反了就把对应 sign 取反
  var SIGN = { 0: 1, 1: 1, 2: 1, 3: 1, 4: 1, 5: 1 };

  function clamp(v, lo, hi) { return v < lo ? lo : (v > hi ? hi : v); }
  function toRad(d) { return d * Math.PI / 180; }

  /* 角度 → 脉宽
   * 口径与固件一致：z_kinematics.c 中 0 号通道为 pwm = 1500 - 2000*θ/270，
   * 即 θ>0（正左）对应 pwm<1500；θ 为负（正右）对应 pwm>1500。
   * 因此实机左摆取 WAVE_LEFT_PWM=1900 时，模型里应输入 θ=-54°。
   * 若实机某个关节转向与模型相反，把 SIGN 中对应项置 -1 即可，换算公式不变。
   * bias 为脉宽层面的零点偏移（us），与固件 dj_bias_pwm 同义。 */
  function angleToPwm(angle, bias) {
    var pwm = PWM_CENTER - 2000 * (SIGN[0] * angle) / NOMINAL_RANGE;
    pwm += (bias || 0);
    return Math.round(clamp(pwm, PWM_LIMIT_MIN, PWM_LIMIT_MAX));
  }

  /* 脉宽 → 角度（angleToPwm 的逆运算） */
  function pwmToAngle(pwm, bias) {
    var d = (PWM_CENTER - ((pwm || PWM_CENTER) - (bias || 0))) * NOMINAL_RANGE / 2000;
    return d / SIGN[0];
  }

  /* 正运动学：给定各关节角，返回关键点（画布坐标由 render 负责，这里返回机械坐标） */
  function forward(pose) {
    var a1 = toRad(pose[1]);
    var a2 = toRad(pose[1] + pose[2]);
    var a3 = toRad(pose[1] + pose[2] + pose[3]);

    var p0 = { r: 0, z: LINKS.baseH };
    var p1 = { r: p0.r + LINKS.j1 * Math.sin(a1), z: p0.z + LINKS.j1 * Math.cos(a1) };
    var p2 = { r: p1.r + LINKS.j2 * Math.sin(a2), z: p1.z + LINKS.j2 * Math.cos(a2) };
    var p3 = { r: p2.r + LINKS.wrist * Math.sin(a3), z: p2.z + LINKS.wrist * Math.cos(a3) };

    return { base: p0, shoulder: p1, elbow: p2, wrist: p3, tip: p3, angles: { a1: a1, a2: a2, a3: a3 } };
  }

  /* 平面 2R 逆解，d1/d2 为各关节相对中位的偏移（度），返回夹爪末端相对肩点的 r,z
   * 注意不含底座抬高：与 planarSolve 的输入口径保持一致，便于互为往返校验。 */
  function planarIK(d1, d2) {
    var a1 = toRad(d1);
    var a2 = toRad(d1 + d2);
    return {
      r: LINKS.j1 * Math.sin(a1) + LINKS.j2 * Math.sin(a2),
      z: LINKS.j1 * Math.cos(a1) + LINKS.j2 * Math.cos(a2)
    };
  }

  /* 逆运动学：从末端目标（相对肩点）求 d1/d2，两连杆几何解 */
  function planarSolve(r, z, elbowUp) {
    var L1 = LINKS.j1, L2 = LINKS.j2;
    var dist = Math.hypot(r, z);
    dist = clamp(dist, Math.abs(L1 - L2) + 1e-6, L1 + L2 - 1e-6);
    var cosA = (L1 * L1 + dist * dist - L2 * L2) / (2 * L1 * dist);
    var angToTarget = Math.atan2(r, z);
    var alpha = Math.acos(clamp(cosA, -1, 1));
    var s = elbowUp ? 1 : -1;
    var a1 = angToTarget - s * alpha;
    var px = L1 * Math.sin(a1), pz = L1 * Math.cos(a1);
    var a2 = Math.atan2(r - px, z - pz);
    return {
      d1: a1 * 180 / Math.PI,
      d2: (a2 - a1) * 180 / Math.PI
    };
  }

  /* 容差是否超限（绝对值比较，角度按度、脉宽按 us） */
  function exceedsTolerance(a, b, tolDeg) {
    return Math.abs(a - b) > tolDeg + 1e-9;
  }

  /* 生成下位机可执行的 #iiiPppppTtttt! 串 */
  function poseToCmd(pose, timeMs) {
    return pose.map(function (deg, i) {
      var pwm = angleToPwm(deg, 0);
      return '#' + String(i).padStart(3, '0') +
        'P' + String(pwm).padStart(4, '0') +
        'T' + String(timeMs).padStart(4, '0') + '!';
    }).join('');
  }

  global.Kin = {
    PWM_CENTER: PWM_CENTER,
    PWM_LIMIT_MIN: PWM_LIMIT_MIN,
    PWM_LIMIT_MAX: PWM_LIMIT_MAX,
    NOMINAL_RANGE: NOMINAL_RANGE,
    JOINT_RANGE: JOINT_RANGE,
    LINKS: LINKS,
    JOINTS: JOINTS,
    SIGN: SIGN,
    clamp: clamp,
    toRad: toRad,
    angleToPwm: angleToPwm,
    pwmToAngle: pwmToAngle,
    forward: forward,
    planarIK: planarIK,
    planarSolve: planarSolve,
    exceedsTolerance: exceedsTolerance,
    poseToCmd: poseToCmd
  };
})(window);
