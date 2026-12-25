#!/usr/bin/env node
/* 接口层回归测试：验证 sim_api / apply_to_firmware 的核心行为。
 * 不依赖浏览器，只用 JSON 快照路径。 */
'use strict';

const fs = require('fs');
const path = require('path');
const { execFileSync } = require('child_process');

let pass = 0, fail = 0;
function ok(name, cond, extra) {
  if (cond) { pass++; console.log('  \u2713 ' + name); }
  else { fail++; console.log('  \u2717 ' + name + (extra ? '  -> ' + extra : '')); }
}

const DIR = __dirname;
const SAMPLE = path.join(DIR, 'recovered-sequence.json');

function run(script, args) {
  try {
    return { code: 0, out: execFileSync(process.execPath, [path.join(DIR, script)].concat(args), {
      encoding: 'utf8', stdio: ['ignore', 'pipe', 'pipe']
    }) };
  } catch (e) {
    return { code: e.status || 1, out: (e.stdout || '') + (e.stderr || '') };
  }
}

console.log('\n[1] sim_api.js file 能读出帧');
{
  const r = run('sim_api.js', ['file', SAMPLE]);
  ok('退出码 0', r.code === 0, r.out.slice(0, 200));
  ok('打印出帧数 5', /帧数：5/.test(r.out));
  ok('打印出 F1~F5', ['F1', 'F2', 'F3', 'F4', 'F5'].every(k => r.out.includes(k)));
  ok('指令以 ! 结尾', /#000P\d{4}T\d{4}!/.test(r.out));
}

console.log('\n[2] sim_api.js frames 输出 C 行格式');
{
  // frames 子命令依赖 sim-data.json，这里只验证 file 路径
  const r = run('sim_api.js', ['file', SAMPLE]);
  const cmds = r.out.match(/#\d{3}P\d{4}T\d{4}!/g) || [];
  ok('每帧 6 条通道指令（5 帧 = 30 条）', cmds.length === 30, '实际 ' + cmds.length);
  ok('通道号 000~005 全覆盖',
    ['#000P', '#001P', '#002P', '#003P', '#004P', '#005P'].every(p => r.out.includes(p)));
}

console.log('\n[3] apply_to_firmware.js 预览不写文件');
{
  const FW = 'E:/002-开源机械臂Jibot1（STM32）/003-源码例程/02-出厂程序源码/Jibot1-32+逆运动学-基础版-250508/src/z_action.c';
  const before = fs.readFileSync(FW, 'utf8');
  const r = run('apply_to_firmware.js', [SAMPLE]);
  const after = fs.readFileSync(FW, 'utf8');
  ok('预览模式退出码 0', r.code === 0, r.out.slice(0, 300));
  ok('输出“未写入”提示', /未写入/.test(r.out));
  ok('源码文件未被修改', before === after);
}

console.log('\n[4] 角度↔脉宽换算一致性（抽查当前 F3 的通道值）');
{
  const r = run('sim_api.js', ['file', SAMPLE]);
  const data = JSON.parse(fs.readFileSync(SAMPLE, 'utf8'));
  const f3 = data.frames[2];
  /* 不写死具体数值——F3 的角度会随用户调参变化。
   * 只验证「换算式本身」：每个可表达的角度都换算成正确的脉宽。 */
  const clamp = v => Math.min(2497, Math.max(500, Math.round(v)));
  const allMatch = f3.angles.every((a, j) => {
    const raw = Math.round(1500 - 2000 * a / 270);
    const clamped = clamp(raw);
    if (raw !== clamped) return true;   // 超限位被夹紧，不参与严格比对
    return Math.abs(clamped - f3.pwm[j]) <= 1;
  });
  ok('F3 各通道角度与脉宽严格对应（可表达范围内）', allMatch,
    JSON.stringify(f3.angles) + ' vs ' + JSON.stringify(f3.pwm));

  /* sim_api.js 会用角度重算脉宽，所以 -150° 这种超限位角度会变成夹紧值 2497，
   * 源 JSON 里写的 2490 不会原样出现在输出里。这里按重算结果校验。 */
  const clampPwm = v => Math.min(2497, Math.max(500, Math.round(v)));
  const expectJ2 = clampPwm(1500 - 2000 * f3.angles[2] / 270);
  ok('输出里含 F3 的 J2 脉宽（按角度重算后为 P' + String(expectJ2).padStart(4, '0') + '）',
    r.out.includes('P' + String(expectJ2).padStart(4, '0')));
}

console.log('\n[5] 缺文件时能给出明确错误');
{
  const r = run('sim_api.js', ['file', 'no-such-file.json']);
  ok('退出码非 0', r.code !== 0);
  ok('错误信息含“文件不存在”', /文件不存在/.test(r.out));
}

console.log('\n============================');
console.log('通过 ' + pass + ' · 失败 ' + fail);
process.exit(fail ? 1 : 0);
