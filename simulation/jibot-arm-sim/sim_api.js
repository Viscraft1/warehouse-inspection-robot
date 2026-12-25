#!/usr/bin/env node
/* 仿真台数据读取接口
 *
 * 目的：让命令行/脚本直接读仿真台保存的动作，不用再靠截图转录。
 *
 * 数据来源有两种，按优先级自动回退：
 *   1) 实时抓取：向仿真台页面注入脚本，把 localStorage 里的动作库打印出来
 *      （需要页面在浏览器里打开着，且能连到调试端口）
 *   2) 离线快照：读 sim-data.json —— 用户在仿真台点「导出 JSON」得到的文件
 *
 * 用法：
 *   node sim_api.js list                      列出动作库里所有动作
 *   node sim_api.js show <名称>               打印某动作的帧与指令
 *   node sim_api.js frames <名称>             直接输出 C 帧表行
 *   node sim_api.js file <路径.json>          直接读导出的 JSON 文件
 *   node sim_api.js live                      尝试从浏览器实时抓取
 */
'use strict';

const fs = require('fs');
const path = require('path');

/* 与仿真台 storage.js 保持一致的 key */
const KEY_LIB = 'jibot1.sim.library.v1';
const KEY_EDIT = 'jibot1.sim.editing.v1';

const PWM_MIN = 500;
const PWM_MAX = 2497;

function clampPwm(v) {
  const n = Math.round(v);
  if (n < PWM_MIN) return PWM_MIN;
  if (n > PWM_MAX) return PWM_MAX;
  return n;
}

/* 与 kinematics.js 完全一致的换算，避免两处公式漂移 */
function angleToPwm(angle) {
  return clampPwm(1500 - 2000 * angle / 270);
}

function pad(n, w) { return String(n).padStart(w, '0'); }

function poseToCmd(pose, timeMs) {
  const t = Math.max(20, Math.min(9999, Math.round(timeMs)));
  return pose.map(function (deg, i) {
    return '#' + pad(i, 3) + 'P' + pad(angleToPwm(deg), 4) + 'T' + pad(t, 4) + '!';
  }).join('');
}

/* 一帧 → C 帧表行 */
function frameToCLine(pose, timeMs, idx) {
  return '\t"' + poseToCmd(pose, timeMs) + '",' + (idx !== undefined ? '  // F' + idx : '');
}

function readJSONFile(p) {
  const abs = path.resolve(p);
  if (!fs.existsSync(abs)) {
    throw new Error('文件不存在: ' + abs);
  }
  return JSON.parse(fs.readFileSync(abs, 'utf8'));
}

/* 从导出的 JSON（buildExport 的 schema）取出帧 */
function framesFromExport(data) {
  if (!Array.isArray(data.frames)) {
    throw new Error('缺少 frames 数组');
  }
  return data.frames.map(function (f) {
    const pose = f.angles || (f.pwm || []).map(function (p) {
      return (1500 - p) * 270 / 2000;
    });
    if (!Array.isArray(pose) || pose.length < 6) {
      throw new Error('每帧需要 6 个通道');
    }
    return { pose: pose.slice(0, 6), tsd: f.transitionMs || 1500 };
  });
}

/* 从动作库条目（localStorage 里的结构）取出帧 */
function framesFromLibraryItem(item) {
  if (!Array.isArray(item.frames)) {
    throw new Error('动作条目缺少 frames');
  }
  return item.frames.map(function (f) {
    const pose = f.pose || f.angles;
    if (!Array.isArray(pose) || pose.length < 6) {
      throw new Error('每帧需要 6 个通道');
    }
    return { pose: pose.slice(0, 6), tsd: f.tsd || f.transitionMs || 1500 };
  });
}

function printFrames(name, frames) {
  console.log('动作：' + name + '   帧数：' + frames.length);
  console.log('');
  frames.forEach(function (f, i) {
    console.log('F' + (i + 1) + '  角度=[' +
      f.pose.map(function (v) { return (+v).toFixed(1); }).join(', ') +
      ']  T' + f.tsd + 'ms');
    console.log('     ' + poseToCmd(f.pose, f.tsd));
  });
}

/* 尝试从浏览器实时抓取（依赖 CDP，需浏览器以 --remote-debugging-port 启动） */
async function tryLive() {
  const url = 'http://127.0.0.1:9222/json';
  let targets;
  try {
    const res = await fetch(url, { signal: AbortSignal.timeout(1500) });
    targets = await res.json();
  } catch (e) {
    throw new Error('连不上浏览器调试端口 9222：' + e.message +
      '\n请用 --remote-debugging-port=9222 启动 Chrome/Edge 后再试，或改用导出 JSON 的方式。');
  }

  const page = targets.find(function (t) {
    return t.type === 'page' && /jibot-arm-sim|index\.html/.test(t.url || '');
  });
  if (!page) {
    throw new Error('没找到打开着 index.html 的标签页。请先打开仿真台页面。');
  }

  const WS = require('ws');
  const ws = new WS(page.webSocketDebuggerUrl);

  return new Promise(function (resolve, reject) {
    const timer = setTimeout(function () { reject(new Error('CDP 超时')); }, 4000);

    ws.on('open', function () {
      ws.send(JSON.stringify({
        id: 1,
        method: 'Runtime.evaluate',
        params: {
          returnByValue: true,
          expression: `
            (function () {
              var lib = localStorage.getItem('${KEY_LIB}');
              var edit = localStorage.getItem('${KEY_EDIT}');
              return JSON.stringify({
                library: lib ? JSON.parse(lib) : [],
                editing: edit ? JSON.parse(edit) : null
              });
            })()
          `
        }
      }));
    });

    ws.on('message', function (raw) {
      const msg = JSON.parse(raw.toString());
      if (msg.id !== 1) return;
      clearTimeout(timer);
      ws.close();
      if (msg.error) { reject(new Error(JSON.stringify(msg.error))); return; }
      try {
        resolve(JSON.parse(msg.result.result.value));
      } catch (e) {
        reject(new Error('解析返回值失败：' + e.message));
      }
    });

    ws.on('error', function (e) {
      clearTimeout(timer);
      reject(new Error('WebSocket 错误：' + e.message));
    });
  });
}

function usage() {
  console.log([
    '仿真台数据读取接口',
    '',
    '  node sim_api.js list                 列出动作库',
    '  node sim_api.js show <名称>          打印某动作的帧与指令',
    '  node sim_api.js frames <名称>        输出 C 帧表行（可直接粘进 SEQ_FRAMES[]）',
    '  node sim_api.js file <路径.json>     直接读导出的 JSON 文件',
    '  node sim_api.js live                 从浏览器实时抓取 action 库',
    '',
    '离线用法：在仿真台点「导出 JSON」，把文件路径传给 file 子命令。'
  ].join('\n'));
}

async function main() {
  const cmd = process.argv[2];
  const arg = process.argv[3];

  if (!cmd || cmd === '-h' || cmd === '--help') { usage(); return; }

  if (cmd === 'file') {
    if (!arg) throw new Error('需要 JSON 文件路径');
    const data = readJSONFile(arg);
    const frames = framesFromExport(data);
    printFrames(data.name || path.basename(arg), frames);
    return;
  }

  if (cmd === 'live' || cmd === 'live-json') {
    const data = await tryLive();

    /* live-json：给 apply_to_firmware.js 用的机器可读输出（纯 JSON，无日志） */
    if (cmd === 'live-json') {
      const lib = data.library || [];
      let frames = null;
      let name = null;

      if (arg && lib.length) {
        const hit = lib.filter(function (x) { return x.name === arg; })[0];
        if (hit) { frames = framesFromLibraryItem(hit); name = hit.name; }
      }
      if (!frames && data.editing && Array.isArray(data.editing.keyframes) && data.editing.keyframes.length) {
        frames = framesFromLibraryItem({ frames: data.editing.keyframes });
        name = arg || '（未保存的当前编辑）';
      }
      if (!frames && lib.length === 1) {
        frames = framesFromLibraryItem(lib[0]);
        name = lib[0].name;
      }
      if (!frames) {
        throw new Error('动作库里没有可用序列（指定名称、或先在仿真台记录至少一帧）');
      }

      console.log(JSON.stringify({
        schema: 'jibot1-arm-sequence/1',
        name: name,
        frames: frames.map(function (f, i) {
          return {
            index: i + 1,
            angles: f.pose.map(function (v) { return +(+v).toFixed(2); }),
            transitionMs: f.tsd
          };
        })
      }));
      return;
    }

    const lib = data.library || [];
    if (!lib.length) {
      console.log('动作库为空。' + (data.editing ? '当前有一份未保存的编辑序列。' : ''));
      if (data.editing && Array.isArray(data.editing.keyframes)) {
        const frames = framesFromLibraryItem({ frames: data.editing.keyframes });
        printFrames('（未保存的当前编辑）', frames);
      }
      return;
    }
    lib.forEach(function (item, i) {
      console.log((i + 1) + '. ' + item.name + '   ' + (item.frames || []).length + ' 帧');
    });
    return;
  }

  if (cmd === 'list' || cmd === 'show' || cmd === 'frames') {
    if (fs.existsSync('sim-data.json')) {
      const data = readJSONFile('sim-data.json');
      const lib = data.library || [];
      if (cmd === 'list') {
        lib.forEach(function (item, i) {
          console.log((i + 1) + '. ' + item.name + '   ' + (item.frames || []).length + ' 帧');
        });
        return;
      }
      const target = lib.filter(function (x) { return x.name === arg; })[0];
      if (!target) throw new Error('动作库里没有「' + arg + '」');
      const frames = framesFromLibraryItem(target);
      if (cmd === 'frames') {
        frames.forEach(function (f, i) { console.log(frameToCLine(f.pose, f.tsd, i + 1)); });
      } else {
        printFrames(target.name, frames);
      }
      return;
    }
    throw new Error('没有 sim-data.json。请先在仿真台导出 JSON，或改用 file 子命令指定路径。');
  }

  usage();
}

main().catch(function (e) {
  console.error('错误：' + e.message);
  process.exit(1);
});
