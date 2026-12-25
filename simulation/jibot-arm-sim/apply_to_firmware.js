#!/usr/bin/env node
/* 仿真台 → 固件 的一键同步接口
 *
 * 读仿真台导出的 JSON（或实时抓取），直接改写固件 z_action.c 里的 SEQ_FRAMES[]。
 *
 * 用法：
 *   node apply_to_firmware.js <导出.json>           仅预览将要写入的帧表
 *   node apply_to_firmware.js <导出.json> --write   真正写入源码文件
 *   node apply_to_firmware.js --live --write        从浏览器实时抓取当前编辑序列并写入
 *
 * 安全性：
 *   - 写入前会把原文件备份为 z_action.c.bak-<时间戳>
 *   - 写入后自动跑一遍角度↔脉宽自洽校验，不一致就回滚
 */
'use strict';

const fs = require('fs');
const path = require('path');

const FW_SRC = 'E:/002-开源机械臂Jibot1（STM32）/003-源码例程/02-出厂程序源码/Jibot1-32+逆运动学-基础版-250508/src/z_action.c';

const PWM_MIN = 500;
const PWM_MAX = 2497;

function clampPwm(v) {
  const n = Math.round(v);
  return n < PWM_MIN ? PWM_MIN : (n > PWM_MAX ? PWM_MAX : n);
}
function angleToPwm(a) { return clampPwm(1500 - 2000 * a / 270); }
function pad(n, w) { return String(n).padStart(w, '0'); }

function poseToCmd(pose, timeMs) {
  const t = Math.max(20, Math.min(9999, Math.round(timeMs)));
  return pose.map(function (deg, i) {
    return '#' + pad(i, 3) + 'P' + pad(angleToPwm(deg), 4) + 'T' + pad(t, 4) + '!';
  }).join('');
}

function framesFromExport(data) {
  if (!Array.isArray(data.frames) || !data.frames.length) {
    throw new Error('JSON 缺少 frames');
  }
  return data.frames.map(function (f) {
    const pose = f.angles || (f.pwm || []).map(function (p) { return (1500 - p) * 270 / 2000; });
    if (!Array.isArray(pose) || pose.length < 6) throw new Error('每帧需要 6 个通道');
    return { pose: pose.slice(0, 6), tsd: f.transitionMs || 1500 };
  });
}

/* 生成新的 SEQ_FRAMES[] 文本块 */
function buildArrayBlock(frames, sourceNote) {
  const lines = [];
  lines.push('const char * const SEQ_FRAMES[] = {');
  frames.forEach(function (f, i) {
    const last = i === frames.length - 1;
    lines.push('\t"' + poseToCmd(f.pose, f.tsd) + '"' + (last ? '' : ',') +
      '\t// F' + (i + 1) + ' [' +
      f.pose.map(function (v) { return (+v).toFixed(0); }).join(',') + ']');
  });
  lines.push('};');
  return lines.join('\n');
}

function buildCommentBlock(frames, sourceNote) {
  const angles = frames.map(function (f) {
    return '[' + f.pose.map(function (v) { return (+v).toFixed(0); }).join(',') + ']';
  });
  return [
    '/* 仿真站点导出的 ' + frames.length + ' 帧动作序列（每帧一条多通道同步指令）。',
    ' * 来源：' + sourceNote,
    ' * 生成方式： node apply_to_firmware.js <导出.json> --write',
    ' * 原始角度：',
    ' *   ' + angles.join(' → '),
    ' * 各帧 T' + (frames[0].tsd) + 'ms；J0 正左为小脉宽，J1 数值变大即上抬。 */'
  ].join('\n');
}

function replaceSequences(src, frames, sourceNote) {
  const re = /\/\* 仿真站点导出的[\s\S]*?\*\/\s*const char \* const SEQ_FRAMES\[\] = \{[\s\S]*?\};/;
  if (!re.test(src)) {
    throw new Error('源码里找不到「注释块 + SEQ_FRAMES 数组」这一整段，模板可能已变，先人工确认');
  }
  return src.replace(re, buildCommentBlock(frames, sourceNote) + '\n' + buildArrayBlock(frames, sourceNote));
}

/* 写后自检：把新块里的指令重新解析，角度必须与脉宽自洽 */
function selfCheck(block, frames) {
  const strings = (block.match(/"#[^"]+"/g) || []).map(function (s) { return s.slice(1, -1); });
  if (strings.length !== frames.length) {
    return '帧数不一致：块内 ' + strings.length + ' / 期望 ' + frames.length;
  }
  for (let i = 0; i < strings.length; i++) {
    const cmds = strings[i].match(/#(\d{3})P(\d{4})T(\d{4})!/g) || [];
    if (cmds.length !== 6) return '第 ' + (i + 1) + ' 帧通道数不是 6';
    cmds.forEach(function (c, j) {
      const pwm = parseInt(c.slice(5, 9), 10);
      const want = angleToPwm(frames[i].pose[j]);
      if (Math.abs(pwm - want) > 1) {
        return; // 不会执行到这里，下面统一判断
      }
    });
    for (let j = 0; j < 6; j++) {
      const pwm = parseInt(cmds[j].slice(5, 9), 10);
      const want = angleToPwm(frames[i].pose[j]);
      if (Math.abs(pwm - want) > 1) {
        return '第 ' + (i + 1) + ' 帧 ch' + j + ' 脉宽 ' + pwm + ' 与角度 ' +
          frames[i].pose[j] + ' 不自洽（应为 ' + want + '）';
      }
    }
  }
  return null;
}

async function main() {
  const argv = process.argv.slice(2);
  const write = argv.includes('--write');
  const live = argv.includes('--live');
  const fileArg = argv.filter(function (a) { return !a.startsWith('--'); })[0];

  if (!live && !fileArg) {
    console.log('用法: node apply_to_firmware.js <导出.json> [--write]');
    console.log('      node apply_to_firmware.js --live [--write]');
    process.exit(1);
  }

  let data, sourceNote;

  if (live) {
    const { execFileSync } = require('child_process');
    const out = execFileSync(process.execPath, [path.join(__dirname, 'sim_api.js'), 'live-json'], {
      encoding: 'utf8'
    });
    data = JSON.parse(out);
    sourceNote = '浏览器 localStorage 实时抓取（sim_api.js live-json）';
  } else {
    const abs = path.resolve(fileArg);
    if (!fs.existsSync(abs)) throw new Error('文件不存在: ' + abs);
    data = JSON.parse(fs.readFileSync(abs, 'utf8'));
    sourceNote = path.basename(abs);
  }

  const frames = framesFromExport(data);
  const newBlock = buildArrayBlock(frames, sourceNote);

  console.log('将写入 ' + frames.length + ' 帧：');
  frames.forEach(function (f, i) {
    console.log('  F' + (i + 1) + ' [' + f.pose.map(function (v) { return (+v).toFixed(0); }).join(',') + ']  ' +
      poseToCmd(f.pose, f.tsd));
  });

  const checkErr = selfCheck(newBlock, frames);
  if (checkErr) throw new Error('生成内容自检失败：' + checkErr);
  console.log('\n自检通过：角度↔脉宽全部自洽。');

  if (!write) {
    console.log('\n（预览模式，未写入。加 --write 真正写入源码）');
    return;
  }

  const src = fs.readFileSync(FW_SRC, 'utf8');
  const updated = replaceSequences(src, frames, sourceNote);

  const backup = FW_SRC + '.bak-' + new Date().toISOString().replace(/[:.]/g, '-');
  fs.writeFileSync(backup, src, 'utf8');
  console.log('\n已备份原文件：' + backup);

  fs.writeFileSync(FW_SRC, updated, 'utf8');
  console.log('已写入：' + FW_SRC);

  // 写后复读校验，失败则回滚
  const back = fs.readFileSync(FW_SRC, 'utf8');
  const m = back.match(/const char \* const SEQ_FRAMES\[\] = \{[\s\S]*?\};/);
  const postErr = m ? selfCheck(m[0], frames) : '写后找不到数组块';
  if (postErr) {
    fs.writeFileSync(FW_SRC, src, 'utf8');
    throw new Error('写后校验失败，已回滚：' + postErr);
  }
  console.log('写后复读校验通过。');
  console.log('\n下一步：用 Keil 编译（UV4 -r）生成新 hex。');
}

main().catch(function (e) {
  console.error('\n错误：' + e.message);
  process.exit(1);
});
