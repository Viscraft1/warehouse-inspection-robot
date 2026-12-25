/* 应用主逻辑：拖动编辑、关键帧记录、插值播放、动作库与导入导出。 */
(function () {
  'use strict';

  var Kin = window.Kin;
  var View = window.View;
  var Store = window.Store;

  var canvas = document.getElementById('cv');
  var ctx = canvas.getContext('2d');

  var state = {
    pose: [0, 0, 0, 0, 0, 0],
    keyframes: [],
    bias: 0,
    tol: 2,
    tsd: 1500,
    mode: 'idle',          // idle | play
    playIndex: -1,
    loop: false,
    dragJoint: null,
    hoverJoint: null,
    showCode: true,
    showTrail: true,
    trail: [],
    lastTip: null
  };

  /* ---------- 工具 ---------- */

  function $(id) { return document.getElementById(id); }

  function setStatus(msg, kind) {
    var el = $('status');
    el.textContent = msg;
    el.style.color = kind === 'warn' ? '#d29922' : (kind === 'ok' ? '#3fb950' : '');
  }

  function round1(v) { return Math.round(v * 10) / 10; }

  function clonePose(p) { return p.slice(); }

  function lerp(a, b, t) { return a + (b - a) * t; }

  function easeInOut(t) {
    return t < 0.5 ? 2 * t * t : 1 - Math.pow(-2 * t + 2, 2) / 2;
  }

  function pushTrail() {
    var pts = View.keyPoints(state.pose, canvas);
    var tip = pts.wrist;
    if (state.lastTip) {
      if (Math.hypot(tip.x - state.lastTip.x, tip.y - state.lastTip.y) < 2) return;
    }
    state.lastTip = tip;
    state.trail.push(tip);
    if (state.trail.length > 900) state.trail.shift();
  }

  /* ---------- 关节面板 ---------- */

  /* 关节滑杆也要走同一条平滑通道，保证“拖”和“拉滑杆”手感一致 */
  function setJointFromSlider(i, deg) {
    driveSmooth(i, deg);
  }

  function buildJointPanel() {
    var box = $('joints');
    box.innerHTML = '';
    Kin.JOINTS.forEach(function (j) {
      var row = document.createElement('div');
      row.className = 'joint';
      row.style.setProperty('--c', j.color);
      row.dataset.jid = j.id;

      var top = document.createElement('div');
      top.className = 'top';
      top.innerHTML = '<span class="name">' + j.short + ' ' + j.name + '</span>' +
        '<span class="deg"><b data-deg>0.0°</b></span>';

      var slider = document.createElement('input');
      slider.type = 'range';
      slider.min = j.min;
      slider.max = j.max;
      slider.step = 0.5;
      slider.value = 0;
      slider.dataset.jid = j.id;

      var meta = document.createElement('div');
      meta.className = 'meta';

      slider.addEventListener('input', function () {
        var deg = parseFloat(slider.value);

        /* 0 号底座是三维里的偏航，走即时赋值；
         * 1~5 号俯仰/开合关节统一走平滑通道，与鼠标拖动同一套手感。 */
        if (j.id === 0) {
          state.pose[0] = deg;
          state.bias = Math.round((1500 - Kin.angleToPwm(deg, 0)));
          $('bias').value = Kin.clamp(state.bias, -500, 500);
          onBiasInput();
        } else {
          setJointFromSlider(j.id, deg);
        }
        pushTrail();
        draw();
      });

      row.appendChild(top);
      row.appendChild(slider);
      row.appendChild(meta);
      box.appendChild(row);
    });
  }

  function syncJointPanel() {
    var rows = $('joints').children;
    for (var i = 0; i < rows.length; i++) {
      var row = rows[i];
      var jid = +row.dataset.jid;
      var deg = state.pose[jid];
      var pwm = Kin.angleToPwm(deg, 0);
      row.querySelector('[data-deg]').textContent = (deg >= 0 ? '+' : '') + deg.toFixed(1) + '°';
      row.querySelector('input').value = deg;
      var j = Kin.JOINTS[jid];
      var nearLimit = (pwm <= Kin.PWM_LIMIT_MIN + 5 || pwm >= Kin.PWM_LIMIT_MAX - 5);
      row.querySelector('.meta').innerHTML =
        'PWM <b>' + pwm + '</b> · 量程 ' + j.min + '~' + j.max + '°' +
        (nearLimit ? ' <span class="warnline">⚠ 贴近脉宽硬限位</span>' : '');
      row.classList.toggle('active', state.dragJoint === jid);
    }
  }

  /* ---------- 关键帧列表 ---------- */

  function renderKeyframes() {
    var list = $('kfList');
    list.innerHTML = '';
    state.keyframes.forEach(function (kf, i) {
      var li = document.createElement('li');
      li.dataset.idx = i;
      if (state.mode === 'play' && state.playIndex === i) li.classList.add('playing');

      var idx = document.createElement('span');
      idx.className = 'idx';
      idx.textContent = (i + 1) + '.';

      var deg = document.createElement('span');
      deg.className = 'deg';
      deg.textContent = kf.pose.map(function (v) { return v.toFixed(0); }).join(' / ') +
        '  ·T' + kf.tsd + 'ms';

      var go = document.createElement('button');
      go.textContent = '回放';
      go.addEventListener('click', function () {
        stopPlay();
        state.pose = clonePose(kf.pose);
        state.trail.length = 0;
        state.lastTip = null;
        pushTrail();
        syncAll();
        setStatus('已跳到第 ' + (i + 1) + ' 帧', 'ok');
      });

      var del = document.createElement('button');
      del.textContent = '删';
      del.addEventListener('click', function () {
        state.keyframes.splice(i, 1);
        stopPlay();
        persistEditing();
        renderKeyframes();
        $('kfCount').textContent = state.keyframes.length;
      });

      li.appendChild(idx);
      li.appendChild(deg);
      li.appendChild(go);
      li.appendChild(del);
      list.appendChild(li);
    });
    $('kfCount').textContent = state.keyframes.length;
    $('kfList').querySelectorAll('li').forEach(function (li, i) {
      li.classList.toggle('playing', state.mode === 'play' && state.playIndex === i);
    });
  }

  /* ---------- 播放 ---------- */

  var playRaf = 0;

  function stopPlay() {
    state.mode = 'idle';
    state.playIndex = -1;
    if (playRaf) { cancelAnimationFrame(playRaf); playRaf = 0; }
    renderKeyframes();
  }

  function playFrom(startIdx) {
    if (!state.keyframes.length) {
      setStatus('还没有关键帧，先记录一个姿态', 'warn');
      return;
    }
    stopPlay();
    state.mode = 'play';
    state.playIndex = startIdx || 0;
    state.pose = clonePose(state.keyframes[state.playIndex].pose);
    state.trail.length = 0;
    state.lastTip = null;
    pushTrail();
    syncAll();
    stepFrame();
  }

  function stepFrame() {
    var idx = state.playIndex;
    if (idx >= state.keyframes.length - 1) {
      if (state.loop) {
        state.playIndex = 0;
        state.pose = clonePose(state.keyframes[0].pose);
        syncAll();
        stepFrame();
        return;
      }
      state.mode = 'idle';
      state.playIndex = -1;
      renderKeyframes();
      setStatus('播放结束', 'ok');
      return;
    }

    var from = clonePose(state.keyframes[idx].pose);
    var to = state.keyframes[idx + 1].pose;
    var dur = state.keyframes[idx + 1].tsd;
    var t0 = performance.now();

    renderKeyframes();
    setStatus('播放中：第 ' + (idx + 1) + ' → ' + (idx + 2) + ' 帧，' + dur + 'ms');

    function tick(now) {
      if (state.mode !== 'play' || state.playIndex !== idx) return;
      var t = Kin.clamp((now - t0) / dur, 0, 1);
      var k = easeInOut(t);
      for (var i = 0; i < 6; i++) state.pose[i] = lerp(from[i], to[i], k);
      pushTrail();
      syncAll();
      if (t < 1) {
        playRaf = requestAnimationFrame(tick);
      } else {
        state.pose = clonePose(to);
        state.playIndex = idx + 1;
        syncAll();
        playRaf = requestAnimationFrame(function () { stepFrame(); });
      }
    }
    playRaf = requestAnimationFrame(tick);
  }

  /* ---------- 画布拖动 ---------- */

  function canvasPos(ev) {
    var rect = canvas.getBoundingClientRect();
    return {
      x: (ev.clientX - rect.left) * (canvas.width / rect.width),
      y: (ev.clientY - rect.top) * (canvas.height / rect.height)
    };
  }

  /* 命中测试：按实际像素距离选最近的手柄，而非固定优先级。
   * 三个手柄同心圆叠在腕点、肘点、肩点，固定顺序会让 J2 在某些位置永远被 tip 抢走。
   * J2 额外支持“点小臂任意位置即可拖动”：肘、腕两点相距仅几十像素时纯靠手柄很难点中，
   * 允许抓在连杆上更符合直觉。 */
  function distToSegment(p, a, b) {
    var vx = b.x - a.x, vy = b.y - a.y;
    var wx = p.x - a.x, wy = p.y - a.y;
    var len2 = vx * vx + vy * vy;
    if (len2 === 0) return Math.hypot(wx, wy);
    var t = Kin.clamp((wx * vx + wy * vy) / len2, 0, 1);
    return Math.hypot(p.x - (a.x + t * vx), p.y - (a.y + t * vy));
  }

  function hitTest(pos) {
    var pts = View.keyPoints(state.pose, canvas);
    var cands = [
      { key: 'tip', pt: pts.wrist, r: 26 },
      { key: 2, pt: pts.elbow, r: 24 },
      { key: 1, pt: pts.shoulder, r: 22 }
    ];
    var best = null, bestScore = Infinity;
    cands.forEach(function (c) {
      var d = Math.hypot(pos.x - c.pt.x, pos.y - c.pt.y);
      if (d > c.r) return;
      /* 归一化距离：离手柄中心越近越优先，避免大半径手柄无脑吃掉小半径的 */
      var score = d / c.r;
      if (score < bestScore) { bestScore = score; best = c.key; }
    });

    /* 手感补强：点中连杆带也算抓住，便于拖动
     * 小臂带 → J2，大臂带 → J1，与画面高亮的连杆保持一致。 */
    if (best === null) {
      if (distToSegment(pos, pts.elbow, pts.wrist) <= 12) return 2;
      if (distToSegment(pos, pts.shoulder, pts.elbow) <= 12) return 1;
    }
    return best;
  }

  /* 拖动时的角度求解。
   * 关键点：用「拖动开始那一刻」记录的基准（肩点像素坐标 / 大臂角），
   * 不能在每次 pointermove 里重算——否则解出角度 → 姿态变化 → 肩/肘位置跟着移动
   * → 下一次求角的原点又变了，形成正反馈振荡。这就是 J2 拖拽抽搐的根因。 */
  var dragAnchor = null;

  /* 按通道取真实行程限位，不在调用点硬编码 ±90。
   * 各关节行程差异很大（见 Kin.JOINT_RANGE），写死会导致大臂永远弯不过 90°。 */
  function clampCh(i, deg) {
    var r = Kin.JOINT_RANGE[i];
    return Kin.clamp(round1(deg), r.min, r.max);
  }

  function beginDrag(kind, pos) {
    var kp = View.keyPoints(state.pose, canvas);

    /* 抓取偏移：按下点若不在回转中心正中心，记录“按下点相对中心的方向角”。
     * 拖动时用 (方向角 - 偏移 - 上游累计角) 作为目标角，臂跟着鼠标平移而不是瞬间弹过去。
     * J1/J2/J3 都用同一套逻辑，只有回转中心和上游角不同。 */
    var grabOff = 0;
    var upstream = 0;
    var centerPx = null;

    if (kind === 1) { centerPx = kp.shoulder; upstream = 0; }
    if (kind === 2) { centerPx = kp.elbow; upstream = state.pose[1]; }

    if (centerPx) {
      grabOff = Math.atan2(pos.x - centerPx.x, centerPx.y - pos.y) * 180 / Math.PI
                - (upstream + state.pose[kind]);
      while (grabOff > 180) grabOff -= 360;
      while (grabOff <= -180) grabOff += 360;
    }

    dragAnchor = {
      kind: kind,
      shoulderPx: kp.shoulder,
      elbowPx: kp.elbow,
      wristPx: kp.wrist,
      pose0: clonePose(state.pose),
      grabOffset: grabOff,
      lastPos: { x: pos.x, y: pos.y },
      startAngle: state.pose[1] + state.pose[2]
    };

    /* 初始化平滑表：按下瞬间 rendered 必须等于当前角，否则会先跳一下再追。
     * 只初始化“这次要动”的通道，避免把其他通道的残留值带进来。 */
    if (kind === 1) { resetSmooth(1); }
    if (kind === 2) { resetSmooth(2); }
    if (kind === 'tip') { resetSmooth(1); resetSmooth(2); }
    if (kind === 5) { resetSmooth(5); }
    if (kind === 0) { resetSmooth(0); }
  }

  /* 阻尼跟随：对 J1/J2 这类角度关节统一生效。
   * 目标角由鼠标解出，渲染角每帧向它逼近，形成惯性手感。
   * J5 夹爪不做运动学插值（它是开合，不是旋转），只做即时赋值。 */
  var SMOOTH_STIFFNESS = 0.22;   // 每帧向目标靠近的比例（越大越跟手）
  var SMOOTH_MAX_STEP = 3.2;     // 单帧最大步进（度），限制甩动时的过冲

  function applyDamping(v) {
    var t = Kin.clamp(v, 0, 100) / 100;
    SMOOTH_STIFFNESS = 1.0 - 0.94 * t;
    SMOOTH_MAX_STEP = 8.0 - 6.8 * t;
    var label = t < 0.12 ? '无' : (t < 0.35 ? '轻' : (t < 0.7 ? '中' : '重'));
    $('dampOut').textContent = label + '（' + Math.round(SMOOTH_STIFFNESS * 100) + '%/帧）';
  }

  /* 通用平滑：smooth 表 { 通道号: {target, rendered} }，与具体关节无关。
   * 关键设计：tick 的存活条件只看“有没有在追”，不看 dragAnchor。
   * 早先版本在 tick 里判 dragAnchor 为空就直接 return，导致松手后锚点被清、
   * 平滑循环随之空转退出，下一次按下时 smooth 表里残留旧 rendered 且 rAF 不再启动，
   * 于是出现“完全拖不动”的假死。现在锚点与平滑彻底解耦。 */
  var smooth = {};
  var smoothRaf = 0;

  function ensureSmooth(i) {
    /* 关键：新建时 target/rendered 都必须取“当前渲染值”，
     * 且必须防住 NaN——state.pose 若已被污染，这里不能把 NaN 继续传下去。 */
    var cur = state.pose[i];
    if (typeof cur !== 'number' || !isFinite(cur)) cur = 0;
    if (!smooth[i]) smooth[i] = { target: cur, rendered: cur };
    if (typeof smooth[i].target !== 'number' || !isFinite(smooth[i].target)) smooth[i].target = cur;
    if (typeof smooth[i].rendered !== 'number' || !isFinite(smooth[i].rendered)) smooth[i].rendered = cur;
    return smooth[i];
  }

  function startSmoothing() {
    if (smoothRaf) return;
    var tick = function () {
      var moving = false;
      Object.keys(smooth).forEach(function (k) {
        var i = +k;
        var s = smooth[i];
        var d = s.target - s.rendered;
        if (Math.abs(d) < 0.02) {
          s.rendered = s.target;
          state.pose[i] = clampCh(i, s.rendered);
          return;
        }
        var step = d * SMOOTH_STIFFNESS;
        if (step > SMOOTH_MAX_STEP) step = SMOOTH_MAX_STEP;
        if (step < -SMOOTH_MAX_STEP) step = -SMOOTH_MAX_STEP;
        s.rendered += step;
        state.pose[i] = clampCh(i, s.rendered);
        moving = true;
      });
      pushTrail();
      syncAll();
      if (moving) {
        smoothRaf = requestAnimationFrame(tick);
      } else {
        smoothRaf = 0;
      }
    };
    smoothRaf = requestAnimationFrame(tick);
  }

  /* 让 smooth 表追上当前 pose：用于程序性改角之后（回中位、载入动作、播放结束） */
  function syncSmoothToPose(list) {
    var idx = list || Object.keys(smooth).map(Number);
    idx.forEach(function (i) {
      if (!smooth[i]) return;
      var cur = state.pose[i];
      if (typeof cur !== 'number' || !isFinite(cur)) return;
      smooth[i].target = cur;
      smooth[i].rendered = cur;
    });
  }
  window.__syncSmoothToPose = syncSmoothToPose;

  /* 目标角 = 当前角，rendered 同步过去（按下瞬间初始化，避免先跳一下） */
  function resetSmooth(i) {
    var s = ensureSmooth(i);
    var cur = state.pose[i];
    if (typeof cur !== 'number' || !isFinite(cur)) cur = s.rendered;
    s.target = cur;
    s.rendered = cur;
  }

  /* 立即写入目标并开始平滑，返回目标值便于调试 */
  function driveSmooth(i, targetDeg) {
    var s = ensureSmooth(i);
    var t = Kin.clamp(targetDeg, Kin.JOINT_RANGE[i].min, Kin.JOINT_RANGE[i].max);
    if (typeof t !== 'number' || !isFinite(t)) return s.target;   // 解算异常时保持原值，不污染状态
    s.target = t;
    startSmoothing();
    return s.target;
  }

  /* ------------------------------------------------------------------
   * 拖动统一口径（J1 / J2 / J3 完全一致，不再各写一套）：
   *   取「被拖关节的回转中心」→ 用鼠标相对该中心的方向角 → 得出目标角。
   * J1 中心 = 肩关节；J2 中心 = 肘关节；J3 中心 = 腕关节。
   * 三者共用同一函数，保证手感一致：同样的鼠标位移产生同样的角度变化。
   * ------------------------------------------------------------------ */

  /* 取某个关节的回转中心（画布像素坐标）。
   * 用 pointerdown 时锁定的几何，避免拖动中姿态变化导致原点漂移（正反馈抖动）。 */
  function jointCenterPx(kind) {
    var view = View.computeView(dragAnchor.pose0, canvas);
    var kp = View.keyPoints(dragAnchor.pose0, canvas);

    if (kind === 1) {
      return kp.shoulder;
    }
    if (kind === 2) {
      /* 肘关节 = 肩点沿大臂方向走 j1 长度 */
      var a1 = Kin.toRad(dragAnchor.pose0[1]);
      return {
        x: kp.shoulder.x + Kin.LINKS.j1 * Math.sin(a1) * view.scale,
        y: kp.shoulder.y - Kin.LINKS.j1 * Math.cos(a1) * view.scale
      };
    }
    return kp.wrist;
  }

  /* 通用单关节拖动：鼠标相对回转中心的方向角 − 抓取偏移 − 上游累计角 = 目标相对角。
   * upstream 是被拖关节之前所有关节角之和（J1 为 0、J2 为 pose[1]、J3 为 pose[1]+pose[2]）。 */
  function dragSingleJoint(kind, pos, upstream) {
    var view = View.computeView(state.pose, canvas);
    var center = jointCenterPx(kind);
    var rr = (pos.x - center.x) / view.scale;
    var zz = (center.y - pos.y) / view.scale;

    if (Math.hypot(rr, zz) < 6) return;    // 贴近回转中心时角度无意义

    var beamAbs = Math.atan2(rr, zz) * 180 / Math.PI;
    var rel = beamAbs - dragAnchor.grabOffset - upstream;
    while (rel > 180) rel -= 360;
    while (rel <= -180) rel += 360;

    driveSmooth(kind, rel);
  }

  /* 拖动求解：所有角度关节都只写 smooth 的目标角，渲染值由弹簧推进。 */
  function applyDrag(pos) {
    if (!dragAnchor) return;
    var view = View.computeView(state.pose, canvas);
    var plane = View.pxToPlane(pos, state.pose, canvas);

    if (dragAnchor.kind === 'tip') {
      /* 末端 IK：直接给出两轴目标角（坐标已含底座抬高补偿） */
      var sol = Kin.planarSolve(plane.r, plane.z - Kin.LINKS.baseH, true);
      driveSmooth(1, sol.d1);
      driveSmooth(2, sol.d2);
      return;
    }

    /* J1 / J2 走同一条路径，手感一致 */
    if (dragAnchor.kind === 1) {
      dragSingleJoint(1, pos, 0);
      return;
    }
    if (dragAnchor.kind === 2) {
      dragSingleJoint(2, pos, dragAnchor.pose0[1]);
      return;
    }

    if (dragAnchor.kind === 5) {
      /* 夹爪：按竖直位移映射开合，同样走平滑 */
      var dy = dragAnchor.lastPos.y - pos.y;
      driveSmooth(5, state.pose[5] + dy * 0.6);
      dragAnchor.lastPos = { x: pos.x, y: pos.y };
      return;
    }

    pushTrail();
    syncAll();
  }

  canvas.addEventListener('pointerdown', function (ev) {
    var pos = canvasPos(ev);
    var hit = hitTest(pos);
    if (hit === null) return;
    stopPlay();
    state.dragJoint = hit;
    beginDrag(hit, pos);
    canvas.setPointerCapture(ev.pointerId);
    applyDrag(pos);
    syncAll();
  });

  canvas.addEventListener('pointermove', function (ev) {
    var pos = canvasPos(ev);
    if (state.dragJoint === null) {
      var h = hitTest(pos);
      if (h !== state.hoverJoint) {
        state.hoverJoint = h;
        canvas.style.cursor = h === null ? 'default' : 'grab';
        draw();
      }
      return;
    }
    applyDrag(pos);
  });

  canvas.addEventListener('pointerup', function (ev) {
    if (state.dragJoint !== null) {
      /* 只清锚点，平滑循环由 tick 自己按“是否还在追”决定是否继续，
       * 这样松手后剩余差距仍会补完，且不会出现下一次拖不动的假死。 */
      dragAnchor = null;
      state.dragJoint = null;
      canvas.releasePointerCapture(ev.pointerId);
      syncAll();
    }
  });

  canvas.addEventListener('pointercancel', function () {
    state.dragJoint = null;
    dragAnchor = null;
    syncAll();
  });

  /* ---------- 交互控件 ---------- */

  function onBiasInput() {
    state.bias = parseInt($('bias').value, 10) || 0;
    $('biasOut').textContent = state.bias;
    draw();
  }

  function persistEditing() {
    Store.saveEditing({
      pose: state.pose,
      keyframes: state.keyframes,
      tol: state.tol,
      tsd: state.tsd,
      bias: state.bias,
      damp: parseFloat($('damp').value) || 45
    });
  }

  $('tol').addEventListener('input', function () {
    state.tol = parseFloat(this.value);
    $('tolOut').textContent = '±' + state.tol + '°';
    persistEditing();
  });

  $('tsd').addEventListener('input', function () {
    state.tsd = parseInt(this.value, 10);
    $('tsdOut').textContent = state.tsd + 'ms';
    persistEditing();
  });

  $('bias').addEventListener('input', onBiasInput);

  $('damp').addEventListener('input', function () {
    applyDamping(parseFloat(this.value));
    persistEditing();
  });

  $('showCode').addEventListener('change', function () {
    state.showCode = this.checked;
    draw();
  });

  $('showTrail').addEventListener('change', function () {
    state.showTrail = this.checked;
    draw();
  });

  $('btnAdd').addEventListener('click', function () {
    var kf = {
      pose: clonePose(state.pose).map(function (v) { return round1(v); }),
      tol: state.tol,
      tsd: state.tsd
    };

    var prev = state.keyframes[state.keyframes.length - 1];
    if (prev && prev.pose.every(function (v, i) { return Math.abs(v - kf.pose[i]) < 1e-6; })) {
      setStatus('这一帧和上一帧完全一样，未重复记录', 'warn');
      return;
    }

    state.keyframes.push(kf);
    persistEditing();
    renderKeyframes();
    setStatus('已记录第 ' + state.keyframes.length + ' 帧', 'ok');
  });

  $('btnPoseGoto').addEventListener('click', function () {
    stopPlay();
    syncAll();
    setStatus('已停在当前姿态', 'ok');
  });

  $('btnPlay').addEventListener('click', function () { playFrom(0); });

  $('btnLoop').addEventListener('click', function () {
    state.loop = !state.loop;
    this.classList.toggle('on', state.loop);
    setStatus(state.loop ? '循环播放：开' : '循环播放：关');
  });

  $('btnHome').addEventListener('click', function () {
    stopPlay();
    state.pose = [0, 0, 0, 0, 0, 0];
    state.trail.length = 0;
    state.lastTip = null;
    pushTrail();
    syncAll();
    setStatus('已回中位（全部 1500）', 'ok');
  });

  /* ---------- 动作库 ---------- */

  function renderLibrary() {
    var lib = Store.loadLibrary();
    var ul = $('libList');
    ul.innerHTML = '';
    if (!lib.length) {
      ul.innerHTML = '<li style="color:#8b949e">动作库为空</li>';
      return;
    }
    lib.forEach(function (item, i) {
      var li = document.createElement('li');

      var nm = document.createElement('span');
      nm.className = 'nm';
      nm.textContent = item.name;

      var n = document.createElement('span');
      n.className = 'n';
      n.textContent = (item.frames ? item.frames.length : 0) + ' 帧';

      var load = document.createElement('button');
      load.textContent = '载入';
      load.addEventListener('click', function () {
        state.keyframes = (item.frames || []).map(function (f) {
          return { pose: f.pose.slice(), tol: f.tol, tsd: f.tsd };
        });
        if (item.bias !== undefined) {
          state.bias = item.bias;
          $('bias').value = Kin.clamp(item.bias, -500, 500);
          $('biasOut').textContent = state.bias;
        }
        stopPlay();
        persistEditing();
        renderKeyframes();
        setStatus('已载入动作「' + item.name + '」', 'ok');
      });

      var del = document.createElement('button');
      del.textContent = '删';
      del.addEventListener('click', function () {
        var lib2 = Store.loadLibrary();
        lib2.splice(i, 1);
        Store.saveLibrary(lib2);
        renderLibrary();
      });

      li.appendChild(nm);
      li.appendChild(n);
      li.appendChild(load);
      li.appendChild(del);
      ul.appendChild(li);
    });
  }

  $('btnSaveLib').addEventListener('click', function () {
    var name = ($('libName').value || '').trim();
    if (!name) { setStatus('先填动作名称', 'warn'); return; }
    if (!state.keyframes.length) { setStatus('还没有关键帧可保存', 'warn'); return; }

    var lib = Store.loadLibrary();
    var item = {
      id: 'act_' + Date.now(),
      name: name,
      createdAt: new Date().toISOString(),
      bias: state.bias,
      frames: state.keyframes.map(function (kf) {
        return { pose: kf.pose.slice(), tol: kf.tol, tsd: kf.tsd };
      })
    };

    var exist = lib.findIndex(function (x) { return x.name === name; });
    if (exist >= 0) lib[exist] = item; else lib.push(item);

    if (Store.saveLibrary(lib)) {
      renderLibrary();
      $('libName').value = '';
      setStatus('已保存动作「' + name + '」', 'ok');
    } else {
      setStatus('保存失败：浏览器存储不可用', 'warn');
    }
  });

  /* ---------- 导入导出 ---------- */

  function download(filename, text, mime) {
    var blob = new Blob([text], { type: mime || 'text/plain;charset=utf-8' });
    var a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = filename;
    document.body.appendChild(a);
    a.click();
    setTimeout(function () {
      URL.revokeObjectURL(a.href);
      a.remove();
    }, 0);
  }

  function currentName() {
    return ($('libName').value || 'jibot-arm-sequence').trim() || 'jibot-arm-sequence';
  }

  $('btnExportJson').addEventListener('click', function () {
    if (!state.keyframes.length) { setStatus('没有关键帧可导出', 'warn'); return; }
    var data = Store.buildExport(currentName(), state.keyframes, {
      bias: state.bias,
      toleranceDeg: state.tol,
      transitionMs: state.tsd
    }, Kin);
    download(currentName() + '.json', JSON.stringify(data, null, 2), 'application/json');
    setStatus('已导出 JSON', 'ok');
  });

  $('btnExportCmd').addEventListener('click', function () {
    if (!state.keyframes.length) { setStatus('没有关键帧可导出', 'warn'); return; }
    download(currentName() + '-cmd.txt', Store.buildCmdText(currentName(), state.keyframes, Kin));
    setStatus('已导出指令 txt', 'ok');
  });

  $('fileImport').addEventListener('change', function (ev) {
    var file = ev.target.files && ev.target.files[0];
    if (!file) return;
    var reader = new FileReader();
    reader.onload = function () {
      try {
        var data = JSON.parse(reader.result);
        if (!data.frames || !Array.isArray(data.frames)) throw new Error('缺少 frames 数组');

        state.keyframes = data.frames.map(function (f) {
          var pose = f.angles || (f.pwm || []).map(function (p) { return Kin.pwmToAngle(p, 0); });
          if (!pose || pose.length < 6) throw new Error('每帧需要 6 个通道');
          return {
            pose: pose.slice(0, 6).map(round1),
            tol: f.toleranceDeg !== undefined ? f.toleranceDeg : state.tol,
            tsd: f.transitionMs !== undefined ? f.transitionMs : state.tsd
          };
        });

        stopPlay();
        persistEditing();
        renderKeyframes();
        setStatus('已导入 ' + state.keyframes.length + ' 帧', 'ok');
      } catch (err) {
        setStatus('导入失败：' + err.message, 'warn');
      }
    };
    reader.readAsText(file);
    ev.target.value = '';
  });

  /* ---------- 主绘制 ---------- */

  function codePanel() {
    if (!state.showCode) return;
    var lines = state.keyframes.map(function (kf, i) {
      return 'F' + (i + 1) + ' ' + Kin.poseToCmd(kf.pose, kf.tsd);
    });
    var x = canvas.width - 16;
    var y = canvas.height - 20;
    ctx.font = '11.5px ui-monospace, Consolas, monospace';
    ctx.textAlign = 'right';
    var shown = lines.slice(-4).reverse();
    shown.forEach(function (ln, k) {
      ctx.fillStyle = 'rgba(210,153,34,0.95)';
      ctx.fillText(ln, x, y - k * 16);
    });
    ctx.fillStyle = 'rgba(139,148,158,0.9)';
    ctx.fillText('latch/countdown: ±' + state.tol + '°   T' + state.tsd + 'ms', x, y - shown.length * 16 - 4);
    ctx.textAlign = 'left';
  }

  function draw() {
    View.render(canvas, state);
    codePanel();
  }

  function syncAll() {
    syncJointPanel();
    persistEditing();
    draw();
  }

  /* ---------- 启动 ---------- */

  function boot() {
    buildJointPanel();

    var saved = Store.loadEditing();
    if (saved) {
      if (saved.pose && saved.pose.length === 6) state.pose = saved.pose.map(round1);
      if (Array.isArray(saved.keyframes)) {
        state.keyframes = saved.keyframes.map(function (kf) {
          return { pose: kf.pose.slice(), tol: kf.tol, tsd: kf.tsd };
        });
      }
      if (typeof saved.tol === 'number') { state.tol = saved.tol; $('tol').value = saved.tol; }
      if (typeof saved.tsd === 'number') { state.tsd = saved.tsd; $('tsd').value = saved.tsd; }
      if (typeof saved.bias === 'number') {
        state.bias = saved.bias;
        $('bias').value = Kin.clamp(saved.bias, -500, 500);
      }
    }

    $('tolOut').textContent = '±' + state.tol + '°';
    $('tsdOut').textContent = state.tsd + 'ms';
    $('biasOut').textContent = state.bias;
    $('damp').value = (typeof state.damp === 'number') ? state.damp : 45;
    applyDamping(parseFloat($('damp').value));
    $('showCode').checked = state.showCode;
    $('showTrail').checked = state.showTrail;

    pushTrail();
    renderKeyframes();
    renderLibrary();
    syncAll();

    setStatus(state.keyframes.length
      ? '已恢复上次编辑：' + state.keyframes.length + ' 帧'
      : '就绪 · 拖动关节或末端手柄开始示教');
  }

  boot();

  /* 暴露少量接口，便于控制台调试与后续自动化 */
  window.Sim = {
    state: state,
    draw: draw,
    syncAll: syncAll,
    playFrom: playFrom,
    stopPlay: stopPlay,
    /* 测试钩子：绕过 DOM 事件直接驱动拖拽管线 */
    __testPointerDown: function (kind, pos) { state.dragJoint = kind; beginDrag(kind, pos); applyDrag(pos); },
    __testPointerMove: function (pos) { applyDrag(pos); },
    __testPointerUp: function () { dragAnchor = null; state.dragJoint = null; }
  };
})();
