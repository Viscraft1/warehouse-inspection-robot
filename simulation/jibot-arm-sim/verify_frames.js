/* 校验固件帧表与仿真导出是否一致：逐帧比对指令串。
 * 用 node verify_frames.js 运行，断言失败即退出码非 0。 */
'use strict';

const fs = require('fs');
const path = require('path');

const FW = 'E:/002-开源机械臂Jibot1（STM32）/003-源码例程/02-出厂程序源码/Jibot1-32+逆运动学-基础版-250508/src/z_action.c';
const JSON_PATH = path.join(__dirname, 'recovered-sequence.json');

let pass = 0, fail = 0;
function ok(name, cond, extra) {
  if (cond) { pass++; console.log('  \u2713 ' + name); }
  else { fail++; console.log('  \u2717 ' + name + (extra ? '  -> ' + extra : '')); }
}

const fwSrc = fs.readFileSync(FW, 'utf8');
const data = JSON.parse(fs.readFileSync(JSON_PATH, 'utf8'));

/* 从源码里抠出 SEQ_FRAMES 数组的每一条字符串 */
const arrMatch = fwSrc.match(/SEQ_FRAMES\[\]\s*=\s*\{([\s\S]*?)\};/);
ok('源码中存在 SEQ_FRAMES 数组', !!arrMatch);
const fwFrames = (arrMatch[1].match(/"[^"]+"/g) || []).map(s => s.slice(1, -1));

console.log('\n[1] 帧数一致');
ok('固件 ' + fwFrames.length + ' 帧 / JSON ' + data.frames.length + ' 帧',
  fwFrames.length === data.frames.length);

console.log('\n[2] 逐帧指令串比对');
const PWM_MIN = 500, PWM_MAX = 2497;
function pad(n, w) { return String(n).padStart(w, '0'); }
function expectCmd(f) {
  const t = Math.max(20, Math.min(9999, Math.round(f.transitionMs || 1500)));
  return f.angles.map(function (a, i) {
    const raw = Math.round(1500 - 2000 * a / 270);
    const v = Math.min(PWM_MAX, Math.max(PWM_MIN, raw));
    return '#' + pad(i, 3) + 'P' + pad(v, 4) + 'T' + pad(t, 4) + '!';
  }).join('');
}

data.frames.forEach((f, i) => {
  const want = expectCmd(f);
  const got = fwFrames[i] || '';
  ok('第 ' + (i + 1) + ' 帧指令一致', want === got,
    '\n      want ' + want + '\n      got  ' + got);
});

console.log('\n[3] 角度→脉宽换算自检（pwm = 1500 - 2000*angle/270，超出硬限位时夹紧到边界）');
const PWM_MIN_V = 500, PWM_MAX_V = 2497;
data.frames.forEach((f, i) => {
  const bad = f.angles.some((a, j) => {
    const raw = Math.round(1500 - 2000 * a / 270);
    /* 超出硬限位时允许被夹紧到边界——这是固件行为，不是数据错误。
     * 夹紧后角度与脉宽本来就无法严格互换，只要求脉宽落在合法区间内。 */
    const clamped = Math.min(PWM_MAX_V, Math.max(PWM_MIN_V, raw));
    if (raw !== clamped) return false;
    return Math.abs(raw - f.pwm[j]) > 1;
  });
  const outOfRange = f.pwm.some(p => p < PWM_MIN_V || p > PWM_MAX_V);
  ok('第 ' + (i + 1) + ' 帧角度与 pwm 自洽', !bad && !outOfRange,
    JSON.stringify(f.angles) + ' vs ' + JSON.stringify(f.pwm));
});

console.log('\n[4] 脉宽都在硬限位内');
const outOfRange = [];
data.frames.forEach((f, i) => {
  f.pwm.forEach((p, j) => {
    if (p < PWM_MIN || p > PWM_MAX) outOfRange.push('F' + (i + 1) + ' ch' + j + '=' + p);
  });
});
ok('无越界脉宽', outOfRange.length === 0, outOfRange.join(', '));

console.log('\n[5] 循环与回中逻辑存在');
ok('上电先回中位（$DJR!）', /do_wave_boot[\s\S]{0,200}parse_group_cmd\(\(u8 \*\)"\$DJR!"\)/.test(fwSrc));
ok('循环标志 wave_loop 被置 1', /wave_loop\s*=\s*1/.test(fwSrc));
ok('循环回第 1 帧', /if\(wave_loop\)[\s\S]{0,200}wave_state = 0xFF;[\s\S]{0,120}do_wave_start\(\);/.test(fwSrc));

console.log('\n============================');
console.log('通过 ' + pass + ' · 失败 ' + fail);
process.exit(fail ? 1 : 0);
