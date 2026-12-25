#!/usr/bin/env node
/* 把仿真站导出的动作序列转成固件可用的 C 帧表。
 *
 * 输入：仿真导出的 JSON（schema = jibot1-arm-sequence/1）
 * 输出：C 数组，每行一条 "#iiiPppppTtttt!#..." 指令串
 *
 * 用法： node gen_frames.js <输入.json> [输出.h]
 */
'use strict';

const fs = require('fs');
const path = require('path');

const PWM_MIN = 500;
const PWM_MAX = 2497;

function clampPwm(v) {
  const n = Math.round(v);
  if (n < PWM_MIN) return PWM_MIN;
  if (n > PWM_MAX) return PWM_MAX;
  return n;
}

function pad(n, w) {
  return String(n).padStart(w, '0');
}

/* 一帧 → 一条指令串。time 由该帧的 transitionMs 决定（最小 20，避免 0 时被当瞬移） */
function frameToCmd(angles, timeMs) {
  const t = Math.max(20, Math.min(9999, Math.round(timeMs)));
  return angles.map(function (pwm, i) {
    return '#' + pad(i, 3) + 'P' + pad(clampPwm(pwm), 4) + 'T' + pad(t, 4) + '!';
  }).join('');
}

function main() {
  const inPath = process.argv[2];
  if (!inPath) {
    console.error('用法: node gen_frames.js <输入.json> [输出.h] [--j0 <目标角度>]');
    console.error('      --j0 <角度>  把所有帧的 0 号通道统一改成该角度（按角度→脉宽重新计算）');
    process.exit(1);
  }

  /* --j0 覆盖：用于“整段动作里底座统一多转 N 度”这类调整 */
  const j0Idx = process.argv.indexOf('--j0');
  let j0Target = null;
  if (j0Idx > 0 && process.argv[j0Idx + 1] !== undefined) {
    j0Target = parseFloat(process.argv[j0Idx + 1]);
    if (!isFinite(j0Target)) {
      console.error('--j0 需要一个数字角度');
      process.exit(1);
    }
  }

  const data = JSON.parse(fs.readFileSync(inPath, 'utf8'));
  if (!Array.isArray(data.frames) || data.frames.length === 0) {
    console.error('输入缺少 frames 数组');
    process.exit(1);
  }

  if (j0Target !== null) {
    const pwm = Math.round(1500 - 2000 * j0Target / 270);
    data.frames.forEach(function (f) {
      f.angles[0] = j0Target;
      if (Array.isArray(f.pwm)) f.pwm[0] = pwm;
    });
    console.error('[--j0] 0 号通道统一改为 ' + j0Target + '° / PWM ' + pwm);
  }

  const name = (data.name || 'sequence').replace(/[^A-Za-z0-9_]/g, '_');
  const outPath = process.argv[3] && process.argv[3].indexOf('--') !== 0 ? process.argv[3] : null;

  const lines = [];
  lines.push('/* 由仿真站导出生成，勿手改。');
  lines.push(' * 源文件：' + path.basename(inPath));
  lines.push(' * 帧数：' + data.frames.length);
  lines.push(' */');

  data.frames.forEach(function (f, idx) {
    const pwm = f.pwm || f.angles;
    if (!Array.isArray(pwm) || pwm.length < 6) {
      console.error('第 ' + (idx + 1) + ' 帧通道数不足 6');
      process.exit(1);
    }
    const cmd = frameToCmd(pwm, f.transitionMs || 1500);
    lines.push('// 第 ' + (idx + 1) + ' 帧  角度=[' +
      f.angles.map(function (v) { return v.toFixed(1); }).join(', ') +
      ']  T' + (f.transitionMs || 1500) + 'ms');
    lines.push('"' + cmd + '",');
  });

  const body = lines.join('\n');
  if (outPath) {
    fs.writeFileSync(outPath, body + '\n', 'utf8');
    console.log('已写出 ' + outPath + '（' + data.frames.length + ' 帧）');
  } else {
    console.log(body);
  }
}

main();
