/* Canvas 2D 侧视渲染：底座用纵向椭圆示意旋转角，俯仰链按 r-z 平面绘制。 */
(function (global) {
  'use strict';

  var BASE = { x: 430, y: 430 };     // 地面基准点（画布内，居中留足上下空间）
  var PX_PER_MM = 1.0;

  /* 视口自适应：把整条手臂的包围盒映射进画布安全区，再做整体缩放。
   * 不这么做的话，J1 打到 ±135° 时末端会跑到画布外，画面只剩一个底座。 */
  var SAFE = { left: 60, right: 60, top: 70, bottom: 90 };

  function computeView(pose, canvas) {
    var Kin = global.Kin;
    var fk = Kin.forward(pose);

    /* canvas 尺寸健壮化：某些调用点（测试桩、离屏场景）可能没有 width/height，
     * 直接相减会得到 NaN，进而把 pose 污染成 null。这里给安全兜底。 */
    var cw = (canvas && isFinite(canvas.width) && canvas.width > 0) ? canvas.width : 860;
    var ch = (canvas && isFinite(canvas.height) && canvas.height > 0) ? canvas.height : 700;

    /* 收集所有关键点，外加夹爪外伸的余量 */
    var pts = [fk.base, fk.shoulder, fk.elbow, fk.wrist];
    var minR = Infinity, maxR = -Infinity, minZ = Infinity, maxZ = -Infinity;
    pts.forEach(function (p) {
      if (p.r < minR) minR = p.r;
      if (p.r > maxR) maxR = p.r;
      if (p.z < minZ) minZ = p.z;
      if (p.z > maxZ) maxZ = p.z;
    });

    var pad = 45;                       // 夹爪/关节圈的视觉余量(mm)
    minR -= pad; maxR += pad;
    minZ = Math.min(minZ, 0) - 10;      // 始终把地面线纳入视野
    maxZ += pad;

    var availW = cw - SAFE.left - SAFE.right;
    var availH = ch - SAFE.top - SAFE.bottom;
    var spanR = Math.max(maxR - minR, 1);
    var spanZ = Math.max(maxZ - minZ, 1);

    /* 留出地板下沿的绘制空间 */
    var scale = Math.min(availW / spanR, availH / spanZ);
    scale = Math.min(scale, 1.15);      // 上限，避免伸得很直时放太大
    scale = Math.max(scale, 0.22);      // 下限，避免折叠时缩成一团
    if (!isFinite(scale) || scale <= 0) scale = 1;

    var centerR = (minR + maxR) / 2;
    var centerZ = (minZ + maxZ) / 2;

    var originX = SAFE.left + availW / 2 - centerR * scale;
    var originY = SAFE.top + availH / 2 + centerZ * scale;
    if (!isFinite(originX)) originX = cw / 2;
    if (!isFinite(originY)) originY = ch - SAFE.bottom;

    return {
      scale: scale,
      originX: originX,
      originY: originY,
      floorY: originY
    };
  }

  function makeMapper(view) {
    return function (r, z) {
      return { x: view.originX + r * view.scale, y: view.originY - z * view.scale };
    };
  }

  function drawFloor(ctx, view) {
    var floorY = view ? view.floorY : BASE.y;
    var g = ctx.createLinearGradient(0, floorY, 0, floorY + 70);
    g.addColorStop(0, 'rgba(88,166,255,0.10)');
    g.addColorStop(1, 'rgba(88,166,255,0)');
    ctx.fillStyle = g;
    ctx.fillRect(0, floorY, ctx.canvas.width, 70);

    ctx.strokeStyle = 'rgba(139,148,158,0.35)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(0, floorY + 0.5);
    ctx.lineTo(ctx.canvas.width, floorY + 0.5);
    ctx.stroke();

    /* 地面网格，给出尺度感；间距按视口缩放，避免放大后过密 */
    var step = 50 * (view ? view.scale : 1);
    if (step < 12) step = 12;
    if (step > 120) step = 120;
    ctx.strokeStyle = 'rgba(139,148,158,0.12)';
    for (var x = (view ? view.originX : 0) % step; x <= ctx.canvas.width; x += step) {
      ctx.beginPath();
      ctx.moveTo(x + 0.5, floorY);
      ctx.lineTo(x + 0.5, floorY + 14);
      ctx.stroke();
    }
  }

  /* 底座：纵向椭圆 + 朝向指针，反映 0 号旋转通道 */
  function drawBase(ctx, p, baseDeg, scale) {
    var k = scale || 1;
    ctx.save();
    ctx.translate(p.x, p.y);
    ctx.scale(k, 1);      // 椭圆宽度随视口缩放，避免小比例时糊成一团

    ctx.fillStyle = '#1c232c';
    ctx.strokeStyle = '#3a4552';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.ellipse(0, 0, 62, 16, 0, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();

    ctx.beginPath();
    ctx.ellipse(0, -8, 40, 11, 0, 0, Math.PI * 2);
    ctx.fillStyle = '#222b35';
    ctx.fill();
    ctx.stroke();

    /* 指针角度：正为左（与 θ>0 为左的口径一致），在椭圆上做投影 */
    var rad = baseDeg * Math.PI / 180;
    var tipX = -Math.sin(rad) * 62;
    var tipY = -Math.cos(rad) * 16;
    ctx.strokeStyle = '#58a6ff';
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    ctx.moveTo(0, -8);
    ctx.lineTo(tipX, -8 + tipY);
    ctx.stroke();

    ctx.beginPath();
    ctx.arc(tipX, -8 + tipY, 4, 0, Math.PI * 2);
    ctx.fillStyle = '#58a6ff';
    ctx.fill();

    ctx.restore();
  }

  function drawBeam(ctx, a, b, width, color) {
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.lineCap = 'round';
    ctx.beginPath();
    ctx.moveTo(a.x, a.y);
    ctx.lineTo(b.x, b.y);
    ctx.stroke();

    /* 亮边，做出金属感 */
    ctx.strokeStyle = 'rgba(255,255,255,0.22)';
    ctx.lineWidth = Math.max(1, width * 0.22);
    ctx.beginPath();
    ctx.moveTo(a.x, a.y);
    ctx.lineTo(b.x, b.y);
    ctx.stroke();
  }

  function drawJoint(ctx, pt, color, radius, active) {
    ctx.beginPath();
    ctx.arc(pt.x, pt.y, radius, 0, Math.PI * 2);
    ctx.fillStyle = '#0b0f14';
    ctx.fill();
    ctx.strokeStyle = color;
    ctx.lineWidth = active ? 3.5 : 2.5;
    ctx.stroke();

    if (active) {
      ctx.beginPath();
      ctx.arc(pt.x, pt.y, radius + 6, 0, Math.PI * 2);
      ctx.strokeStyle = 'rgba(88,166,255,0.45)';
      ctx.lineWidth = 2;
      ctx.stroke();
    }
  }

  /* 夹角弧线，直观看出当前角度 */
  function drawAngleArc(ctx, origin, fromPt, toPt, color) {
    var a0 = Math.atan2(fromPt.y - origin.y, fromPt.x - origin.x);
    var a1 = Math.atan2(toPt.y - origin.y, toPt.x - origin.x);
    ctx.beginPath();
    ctx.arc(origin.x, origin.y, 26, a0, a1, false);
    ctx.strokeStyle = color + '88';
    ctx.lineWidth = 1.5;
    ctx.stroke();
  }

  function drawGripper(ctx, wristPt, angleRad, gripDeg, color, scale) {
    var k = scale || 1;
    var spread = (8 + (gripDeg + 90) / 180 * 20) * k;   // -90 闭合 → +90 张开
    var nx = Math.cos(angleRad), ny = Math.sin(angleRad);   // 沿腕方向
    var px = -ny, py = nx;                                  // 垂直方向

    var tip = { x: wristPt.x + nx * 34 * k, y: wristPt.y + ny * 34 * k };
    ctx.strokeStyle = color;
    ctx.lineWidth = 4;
    ctx.lineCap = 'round';

    [1, -1].forEach(function (s) {
      ctx.beginPath();
      ctx.moveTo(wristPt.x + px * spread * s * 0.4, wristPt.y + py * spread * s * 0.4);
      ctx.lineTo(tip.x + px * spread * s, tip.y + py * spread * s);
      ctx.stroke();
    });
  }

  /* 旋转通道（4 号）用腕部一圈标记表示，避免绘制成幻觉轴 */
  function drawRoll(ctx, wristPt, rollDeg, color) {
    ctx.save();
    ctx.translate(wristPt.x, wristPt.y);
    ctx.rotate(rollDeg * Math.PI / 180);
    ctx.strokeStyle = color;
    ctx.lineWidth = 2;
    ctx.setLineDash([4, 4]);
    ctx.beginPath();
    ctx.arc(0, 0, 15, 0, Math.PI * 2);
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.beginPath();
    ctx.moveTo(-20, 0);
    ctx.lineTo(20, 0);
    ctx.stroke();
    ctx.restore();
  }

  function drawHud(ctx, pose, basePwm) {
    ctx.font = '12.5px ui-monospace, Consolas, monospace';
    ctx.fillStyle = 'rgba(139,148,158,0.95)';
    ctx.fillText('通道  角度      脉宽', 16, 24);
    for (var i = 0; i < pose.length; i++) {
      var y = 44 + i * 18;
      ctx.fillStyle = global.Kin.JOINTS[i].color;
      ctx.fillText(global.Kin.JOINTS[i].short, 16, y);
      ctx.fillStyle = 'rgba(230,237,243,0.9)';
      var pwm = i === 0 ? basePwm : global.Kin.angleToPwm(pose[i], 0);
      ctx.fillText(
        (pose[i] >= 0 ? '+' : '') + pose[i].toFixed(1).padStart(5, ' ') + '  ' + String(pwm).padStart(4, ' '),
        52, y
      );
    }
  }

  function drawTrail(ctx, points) {
    if (!points || points.length < 2) return;
    ctx.beginPath();
    ctx.moveTo(points[0].x, points[0].y);
    for (var i = 1; i < points.length; i++) ctx.lineTo(points[i].x, points[i].y);
    ctx.strokeStyle = 'rgba(63,185,80,0.85)';
    ctx.lineWidth = 2;
    ctx.setLineDash([5, 4]);
    ctx.stroke();
    ctx.setLineDash([]);
  }

  /* 主渲染入口 */
  function render(canvas, state) {
    var ctx = canvas.getContext('2d');
    var Kin = global.Kin;
    var pose = state.pose;

    /* 先算视口，再按同一变换画所有东西——拖动命中用的 keyPoints 也调 computeView，
     * 三者必须共用一套缩放，否则鼠标位置和画面会错位。 */
    var view = computeView(pose, canvas);
    var toPx = makeMapper(view);

    ctx.clearRect(0, 0, canvas.width, canvas.height);
    drawFloor(ctx, view);

    if (state.showTrail && state.trail) drawTrail(ctx, state.trail);

    var fk = Kin.forward(pose);
    var P = {
      base: toPx(fk.base.r, fk.base.z),
      shoulder: toPx(fk.shoulder.r, fk.shoulder.z),
      elbow: toPx(fk.elbow.r, fk.elbow.z),
      wrist: toPx(fk.wrist.r, fk.wrist.z)
    };

    drawBase(ctx, P.base, pose[0], view.scale);

    /* 立柱 */
    ctx.strokeStyle = '#2a333d';
    ctx.lineWidth = Math.max(6, 10 * view.scale);
    ctx.lineCap = 'round';
    ctx.beginPath();
    ctx.moveTo(P.base.x, P.base.y);
    ctx.lineTo(P.shoulder.x, P.shoulder.y);
    ctx.stroke();

    drawBeam(ctx, P.shoulder, P.elbow, Math.max(10, 18 * view.scale), '#8b949e');
    drawBeam(ctx, P.elbow, P.wrist, Math.max(8, 13 * view.scale), '#7d8590');

    /* 拖动时高亮被拖动的连杆，让用户明确知道“现在抓的是哪一段” */
    if (state.dragJoint === 2) {
      ctx.strokeStyle = 'rgba(210,153,34,0.55)';
      ctx.lineWidth = Math.max(18, 26 * view.scale);
      ctx.lineCap = 'round';
      ctx.beginPath();
      ctx.moveTo(P.elbow.x, P.elbow.y);
      ctx.lineTo(P.wrist.x, P.wrist.y);
      ctx.stroke();
    } else if (state.dragJoint === 1) {
      ctx.strokeStyle = 'rgba(63,185,80,0.45)';
      ctx.lineWidth = Math.max(22, 30 * view.scale);
      ctx.lineCap = 'round';
      ctx.beginPath();
      ctx.moveTo(P.shoulder.x, P.shoulder.y);
      ctx.lineTo(P.elbow.x, P.elbow.y);
      ctx.stroke();
    }

    drawGripper(ctx, P.wrist, fk.angles.a3 - Math.PI / 2, pose[5], Kin.JOINTS[5].color, view.scale);

    var a0 = { x: P.shoulder.x, y: P.shoulder.y - 40 * view.scale };
    drawAngleArc(ctx, P.shoulder, a0, P.elbow, Kin.JOINTS[1].color);
    drawAngleArc(ctx, P.elbow, P.shoulder, P.wrist, Kin.JOINTS[2].color);

    drawJoint(ctx, P.shoulder, Kin.JOINTS[1].color, 10, state.hoverJoint === 1 || state.dragJoint === 1);
    drawJoint(ctx, P.elbow, Kin.JOINTS[2].color, 8, state.hoverJoint === 2 || state.dragJoint === 2);
    drawJoint(ctx, P.wrist, Kin.JOINTS[3].color, 7, state.hoverJoint === 3 || state.dragJoint === 3);

    if (pose[4] !== 0) drawRoll(ctx, P.wrist, pose[4], Kin.JOINTS[4].color);

    /* 末端抓手手柄：可直接拖拽做 IK 示教。
     * 半径 26 且不与 J3 腕关节圈重合——两者同心，若用更小半径会出现
     * “看得到 J3 却永远拖不到”的死区，命中测试与视觉必须一致。 */
    var tipActive = state.dragJoint === 'tip';
    ctx.beginPath();
    ctx.arc(P.wrist.x, P.wrist.y, 26, 0, Math.PI * 2);
    ctx.strokeStyle = tipActive ? '#ffffff' : 'rgba(230,237,243,0.30)';
    ctx.lineWidth = tipActive ? 3 : 1.5;
    ctx.setLineDash([3, 5]);
    ctx.stroke();
    ctx.setLineDash([]);

    drawHud(ctx, pose, Kin.angleToPwm(pose[0], state.bias || 0));

    /* 缩放比例角标，避免用户误判“机械臂变短了” */
    ctx.fillStyle = 'rgba(139,148,158,0.75)';
    ctx.font = '11.5px ui-monospace, Consolas, monospace';
    ctx.fillText('视口 ' + Math.round(view.scale * 100) + '%', 16, canvas.height - 46);

    if (state.mode === 'play') {
      ctx.fillStyle = 'rgba(88,166,255,0.9)';
      ctx.font = '13px ui-monospace, Consolas, monospace';
      ctx.fillText('▶ 播放中  frame ' + (state.playIndex + 1) + '/' + state.keyframes.length, 16, canvas.height - 18);
    }
  }

  /* 命中测试用的关键点（画布坐标）。
   * 必须和 render 用同一套 computeView，否则视口缩放后鼠标位置会整体错位。
   * 画布尺寸从 canvas 参数取；未传时回退到默认 860x700。 */
  var LAST_CANVAS = null;

  function setCanvasRef(canvas) { LAST_CANVAS = canvas; }
  function getCanvasRef() { return LAST_CANVAS; }

  function keyPoints(pose, canvas) {
    var cv = canvas || LAST_CANVAS || { width: 860, height: 700 };
    var view = computeView(pose, cv);
    var toPx = makeMapper(view);
    var fk = global.Kin.forward(pose);
    return {
      shoulder: toPx(fk.shoulder.r, fk.shoulder.z),
      elbow: toPx(fk.elbow.r, fk.elbow.z),
      wrist: toPx(fk.wrist.r, fk.wrist.z),
      base: toPx(fk.base.r, fk.base.z),
      view: view
    };
  }

  /* 画布坐标 → 机构平面坐标 r,z（与 Kin.forward 同口径，含底座抬高）。
   * 用同一视口做反变换，保证拖动时“鼠标在哪、臂尖就到哪”。 */
  function pxToPlane(pt, pose, canvas) {
    var cv = canvas || LAST_CANVAS || { width: 860, height: 700 };
    var view = computeView(pose, cv);
    return {
      r: (pt.x - view.originX) / view.scale,
      z: (view.originY - pt.y) / view.scale
    };
  }

  global.View = {
    BASE: BASE,
    PX_PER_MM: PX_PER_MM,
    computeView: computeView,
    makeMapper: makeMapper,
    setCanvasRef: setCanvasRef,
    getCanvasRef: getCanvasRef,
    render: render,
    keyPoints: keyPoints,
    pxToPlane: pxToPlane,
    /* 兼容旧调用点：给定 mm 坐标返回默认视口下的像素 */
    mmToPx: function (r, z) {
      var view = computeView([0, 0, 0, 0, 0, 0], LAST_CANVAS || { width: 860, height: 700 });
      return makeMapper(view)(r, z);
    }
  };
})(window);
