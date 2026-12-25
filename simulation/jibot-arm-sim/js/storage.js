/* 本地持久化：动作库与当前编辑序列都落在 localStorage，刷新不丢。 */
(function (global) {
  'use strict';

  var KEY_LIB = 'jibot1.sim.library.v1';
  var KEY_EDIT = 'jibot1.sim.editing.v1';

  function readJSON(key, fallback) {
    try {
      var raw = global.localStorage.getItem(key);
      if (!raw) return fallback;
      var val = JSON.parse(raw);
      return (val === null || val === undefined) ? fallback : val;
    } catch (e) {
      console.warn('读取本地数据失败：', key, e);
      return fallback;
    }
  }

  function writeJSON(key, val) {
    try {
      global.localStorage.setItem(key, JSON.stringify(val));
      return true;
    } catch (e) {
      console.warn('写入本地数据失败：', key, e);
      return false;
    }
  }

  function loadLibrary() { return readJSON(KEY_LIB, []); }
  function saveLibrary(list) { return writeJSON(KEY_LIB, list); }

  function loadEditing() { return readJSON(KEY_EDIT, null); }
  function saveEditing(state) { return writeJSON(KEY_EDIT, state); }

  /* 导出成可读的结构，同时带上官方指令序列，方便直接贴到串口工具 */
  function buildExport(name, keyframes, meta, Kin) {
    var frames = keyframes.map(function (kf, i) {
      var pwm = kf.pose.map(function (deg) { return Kin.angleToPwm(deg, 0); });
      var tolPwm = kf.pose.map(function (deg, j) {
        return Math.round(Math.abs(Kin.angleToPwm(deg + kf.tol, 0) - pwm[j]));
      });
      return {
        index: i + 1,
        angles: kf.pose.map(function (v) { return +v.toFixed(2); }),
        pwm: pwm,
        toleranceDeg: kf.tol,
        tolerancePwm: tolPwm,
        transitionMs: kf.tsd,
        cmd: Kin.poseToCmd(kf.pose, kf.tsd)
      };
    });

    return {
      schema: 'jibot1-arm-sequence/1',
      name: name || 'untitled',
      createdAt: new Date().toISOString(),
      robot: 'Jibot1-32 (STM32F103C8, ARMCC 5.06)',
      channels: Kin.JOINTS.map(function (j) {
        return { id: j.id, key: j.key, name: j.name, min: j.min, max: j.max };
      }),
      conversion: {
        note: 'channel 0 per z_kinematics.c; other channels are sign-flipped there',
        angleToPwm: 'pwm = 1500 - 2000 * angle / 270',
        pwmToAngle: 'angle = (1500 - pwm) * 270 / 2000',
        pwmLimit: [Kin.PWM_LIMIT_MIN, Kin.PWM_LIMIT_MAX]
      },
      meta: meta || {},
      frames: frames
    };
  }

  /* 导出成串口可直接粘贴的纯文本指令 */
  function buildCmdText(name, keyframes, Kin) {
    var out = [];
    out.push('# ' + (name || 'untitled'));
    out.push('# generated ' + new Date().toISOString());
    out.push('# format: #iiiPppppTtttt!  (iii=channel, pppp=pwm, tttt=ms)');
    out.push('');
    keyframes.forEach(function (kf, i) {
      out.push('# frame ' + (i + 1) + '  angles=[' +
        kf.pose.map(function (v) { return v.toFixed(1); }).join(', ') +
        ']  tol=±' + kf.tol + '°');
      out.push(Kin.poseToCmd(kf.pose, kf.tsd));
      out.push('');
    });
    return out.join('\n');
  }

  global.Store = {
    KEY_LIB: KEY_LIB,
    KEY_EDIT: KEY_EDIT,
    loadLibrary: loadLibrary,
    saveLibrary: saveLibrary,
    loadEditing: loadEditing,
    saveEditing: saveEditing,
    buildExport: buildExport,
    buildCmdText: buildCmdText
  };
})(window);
