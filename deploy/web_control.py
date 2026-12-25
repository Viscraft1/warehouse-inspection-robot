#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Digua 巡检 Web 控制台。

一个常驻进程同时扮演两个角色：

  1. ROS 2 节点
     订阅 /route_strategy/state、/laser_predictive_localizer/score，
     并持有 /route_strategy/start 服务客户端与 cancel / switch_branch 发布器。

  2. HTTP 服务
     给手机浏览器提供控制页面，不需要安装任何 App。

设计目标：手机连上小车的网络后，浏览器打开 http://<车IP>:8080 就能开始巡检，
全程不需要电脑、不需要终端。以后如果加装物理按键，只要把按键事件接到同一套
bridge 方法上（trigger_start / trigger_cancel / trigger_switch）即可，无需改动
任何现有代码。

只依赖 Python 标准库 + rclpy，不需要 pip 安装任何第三方包。

手动运行：
    source /opt/ros/humble/setup.bash
    python3 /root/digua/deploy/web_control.py

可选参数：
    --ros-args -p port:=8080
    --ros-args -p bind_address:=0.0.0.0
    --ros-args -p min_localization_score:=0.35
    --ros-args -p score_stale_sec:=2.0
"""

import json
import signal
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor

from std_msgs.msg import String, Float32, Empty, Int32
from std_srvs.srv import Trigger


# 巡检状态 -> 中文名
STATE_LABELS = {
    "IDLE": "待命",
    "WAITING_SWITCH": "等待方向",
    "TRANSITION": "过渡中",
    "COMPLETED": "已完成",
    "FAILED": "失败",
    "UNKNOWN": "未知",
}

# 允许下发 start 的状态（与 route_strategy_controller.cpp 的判定保持一致）
STARTABLE_STATES = {"IDLE", "COMPLETED", "FAILED", "UNKNOWN"}


def state_label(state):
    """把状态名转成给用户看的中文。"""
    if state in STATE_LABELS:
        return STATE_LABELS[state]
    if state.startswith("ROUTE_"):
        return "巡检中 " + state.split("_", 1)[1]
    return state


def state_color(state):
    if state == "COMPLETED":
        return "#35c46b"
    if state == "FAILED":
        return "#e5544b"
    if state == "IDLE" or state == "UNKNOWN":
        return "#8b9aa8"
    return "#3d8bfd"


class ControlBridge(Node):
    """ROS 与 HTTP 之间的桥。所有跨线程共享的状态都由 self._lock 保护。"""

    def __init__(self):
        super().__init__("digua_web_control")

        self.declare_parameter("port", 8080)
        self.declare_parameter("bind_address", "0.0.0.0")
        self.declare_parameter("min_localization_score", 0.35)
        self.declare_parameter("score_stale_sec", 2.0)

        self._min_score = float(self.get_parameter("min_localization_score").value)
        self._score_stale = float(self.get_parameter("score_stale_sec").value)

        self._lock = threading.Lock()
        self._state = "UNKNOWN"
        self._state_time = 0.0
        self._score = 0.0
        self._score_time = 0.0

        # 订阅：巡检状态
        self.create_subscription(
            String, "/route_strategy/state", self._on_state, 10)
        # 订阅：激光定位分数
        self.create_subscription(
            Float32, "/laser_predictive_localizer/score", self._on_score, 10)

        # 发起巡检：优先用服务（能拿到是否成功的返回）
        self._start_cli = self.create_client(Trigger, "/route_strategy/start")
        # 取消与切分支只有话题接口
        self._cancel_pub = self.create_publisher(Empty, "/route_strategy/cancel", 1)
        self._switch_pub = self.create_publisher(Int32, "/route_strategy/switch_branch", 1)

        self.get_logger().info(
            "web control bridge ready, min_localization_score=%.2f" % self._min_score)

    # ---------- 订阅回调 ----------

    def _on_state(self, msg):
        with self._lock:
            self._state = msg.data if msg.data else "UNKNOWN"
            self._state_time = time.time()

    def _on_score(self, msg):
        with self._lock:
            self._score = float(msg.data)
            self._score_time = time.time()

    # ---------- 状态快照 ----------

    def snapshot(self):
        now = time.time()
        with self._lock:
            state = self._state
            state_age = now - self._state_time if self._state_time else None
            score = self._score
            score_age = now - self._score_time if self._score_time else None

        # 分数太旧说明定位器没在更新，不能信
        score_fresh = score_age is not None and score_age <= self._score_stale
        localized = score_fresh and score >= self._min_score

        start_ready = self._start_cli.service_is_ready()
        state_ok = state in STARTABLE_STATES

        can_start = start_ready and localized and state_ok

        # 给出不能开始的具体原因，方便在页面上直接说明白
        if not start_ready:
            reason = "巡检服务尚未就绪，导航栈可能还在启动"
        elif not score_fresh:
            reason = "还没有收到定位分数，请确认导航栈已启动"
        elif not localized:
            reason = "定位未锁定（%.3f < %.2f）" % (score, self._min_score)
        elif not state_ok:
            reason = "巡检已在运行：%s" % state_label(state)
        else:
            reason = ""

        return {
            "state": state,
            "state_label": state_label(state),
            "state_color": state_color(state),
            "state_age": None if state_age is None else round(state_age, 1),
            "score": round(score, 3),
            "score_age": None if score_age is None else round(score_age, 1),
            "min_score": self._min_score,
            "localized": localized,
            "start_ready": start_ready,
            "can_start": can_start,
            "reason": reason,
        }

    # ---------- 动作 ----------

    def trigger_start(self, force=False):
        snap = self.snapshot()

        if not force:
            if not snap["start_ready"]:
                return False, "巡检服务尚未就绪，请等导航栈启动完成"
            if not snap["localized"]:
                return False, (
                    "已拒绝启动：定位未锁定（分数 %.3f，需要 >= %.2f）。"
                    "定位不准就开跑，车会走错位置。"
                    % (snap["score"], snap["min_score"]))
            if snap["state"] not in STARTABLE_STATES:
                return False, "巡检正在运行（%s），无需重复启动" % snap["state_label"]

        if not self._start_cli.service_is_ready():
            return False, "巡检服务尚未就绪"

        future = self._start_cli.call_async(Trigger.Request())
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(5.0):
            return False, "调用巡检服务超时"

        try:
            result = future.result()
        except Exception as exc:  # noqa: BLE001 - 兜底，避免 HTTP 线程崩掉
            return False, "调用巡检服务失败：%s" % exc

        if result is None:
            return False, "巡检服务没有返回结果"
        return bool(result.success), result.message or "已下发"

    def trigger_cancel(self):
        self._cancel_pub.publish(Empty())
        self.get_logger().info("cancel published")
        return True, "已发送停止指令"

    def trigger_switch(self, direction):
        d = 1 if direction >= 0 else -1
        self._switch_pub.publish(Int32(data=d))
        self.get_logger().info("switch_branch published: %d" % d)
        return True, "已切换为 %s" % ("顺时针" if d > 0 else "逆时针")


PAGE_HTML = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">
<title>Digua 巡检控制台</title>
<style>
:root{--bg:#101418;--card:#1a2027;--line:#2b3540;--fg:#e8eef4;--muted:#8b9aa8;
--ok:#35c46b;--bad:#e5544b;--accent:#3d8bfd;}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent;}
body{margin:0;padding:16px;background:var(--bg);color:var(--fg);font-size:16px;
line-height:1.5;font-family:-apple-system,BlinkMacSystemFont,"Segoe UI","PingFang SC","Microsoft YaHei",sans-serif;}
h1{font-size:19px;font-weight:600;margin:0 0 4px;}
.sub{color:var(--muted);font-size:13px;margin-bottom:18px;}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-bottom:18px;}
.card{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:14px;}
.card.wide{grid-column:1/-1;}
.label{color:var(--muted);font-size:12px;margin-bottom:6px;}
.value{font-size:22px;font-weight:600;letter-spacing:.5px;}
.value.small{font-size:15px;font-weight:400;color:#c3d0dc;}
.dot{display:inline-block;width:9px;height:9px;border-radius:50%;margin-right:7px;vertical-align:middle;}
button{width:100%;padding:18px;font-size:18px;font-weight:600;border:none;border-radius:12px;
color:#fff;background:var(--line);margin-bottom:10px;cursor:pointer;font-family:inherit;}
button.primary{background:var(--accent);}
button.primary:disabled{background:#242c35;color:#61707e;}
button.danger{background:#3a2224;color:#ff9a92;}
button:active{opacity:.72;}
.row{display:flex;gap:8px;}
.row button{margin-bottom:0;font-size:14px;padding:14px 8px;}
.msg{margin-top:14px;padding:12px 14px;border-radius:10px;background:var(--card);
border:1px solid var(--line);font-size:13px;color:var(--muted);min-height:44px;}
.msg.err{color:#ff9a92;border-color:#5a2b28;}
.msg.ok{color:#7ee0a5;border-color:#245139;}
</style>
</head>
<body>
<h1>Digua 巡检控制台</h1>
<div class="sub" id="host">正在连接…</div>

<div class="grid">
  <div class="card">
    <div class="label">巡检状态</div>
    <div class="value" id="state">—</div>
  </div>
  <div class="card">
    <div class="label">定位分数</div>
    <div class="value" id="score">—</div>
  </div>
</div>

<button class="primary" id="btnStart" disabled>开始巡检</button>
<div class="row">
  <button class="danger" id="btnStop">停止</button>
  <button id="btnCw">顺时针</button>
  <button id="btnCcw">逆时针</button>
</div>

<div class="msg" id="msg">正在读取小车状态…</div>

<script>
function setMsg(text, cls){
  var el = document.getElementById('msg');
  el.textContent = text || '';
  el.className = 'msg' + (cls ? ' ' + cls : '');
}
function call(url){
  setMsg('正在下发指令…');
  return fetch(url, {method:'POST'}).then(function(r){return r.json();})
    .then(function(j){
      if (j.ok) { setMsg(j.message, 'ok'); }
      else if (j.needs_force) {
        if (confirm(j.message + '\n\n仍然强行启动吗？')) {
          return fetch(url + (url.indexOf('?') >= 0 ? '&' : '?') + 'force=1', {method:'POST'})
            .then(function(r){return r.json();})
            .then(function(k){ setMsg(k.message, k.ok ? 'ok' : 'err'); });
        } else { setMsg(j.message); }
      }
      else { setMsg(j.message, 'err'); }
    })
    .catch(function(e){ setMsg('请求失败：' + e, 'err'); })
    .then(refresh);
}
function refresh(){
  fetch('/api/status').then(function(r){return r.json();}).then(function(s){
    document.getElementById('host').textContent = s.host || '';
    var st = document.getElementById('state');
    st.textContent = s.state_label + '（' + s.state + '）';
    st.style.color = s.state_color;
    var sc = document.getElementById('score');
    sc.innerHTML = '<span class="dot" style="background:'
      + (s.localized ? 'var(--ok)' : 'var(--bad)') + '"></span>'
      + s.score.toFixed(3) + ' / ' + s.min_score.toFixed(2);
    var btn = document.getElementById('btnStart');
    btn.disabled = !s.can_start;
    if (!s.can_start && s.reason) { setMsg(s.reason); }
  }).catch(function(){
    document.getElementById('host').textContent = '与小车失去连接';
  });
}
document.getElementById('btnStart').onclick = function(){ call('/api/start'); };
document.getElementById('btnStop').onclick  = function(){ call('/api/cancel'); };
document.getElementById('btnCw').onclick    = function(){ call('/api/switch?dir=1'); };
document.getElementById('btnCcw').onclick   = function(){ call('/api/switch?dir=-1'); };
refresh();
setInterval(refresh, 1500);
</script>
</body>
</html>
"""


class Handler(BaseHTTPRequestHandler):
    bridge = None  # 由 main() 注入
    host_label = ""

    def log_message(self, fmt, *args):  # noqa: A003 - 静音访问日志
        pass

    def _respond(self, body, ctype, code=200):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _json(self, obj, code=200):
        self._respond(json.dumps(obj, ensure_ascii=False).encode("utf-8"),
                      "application/json; charset=utf-8", code)

    def do_GET(self):  # noqa: N802
        path = urlparse(self.path).path
        if path in ("/", "/index.html"):
            self._respond(PAGE_HTML.encode("utf-8"), "text/html; charset=utf-8")
        elif path == "/api/status":
            snap = self.bridge.snapshot()
            snap["host"] = self.host_label
            self._json(snap)
        else:
            self._json({"ok": False, "message": "未知路径"}, 404)

    def do_POST(self):  # noqa: N802
        parsed = urlparse(self.path)
        query = parse_qs(parsed.query)
        force = query.get("force", ["0"])[0].lower() in ("1", "true", "yes")

        if parsed.path == "/api/start":
            ok, msg = self.bridge.trigger_start(force=force)
            out = {"ok": ok, "message": msg}
            # 定位没锁定时，前端会再问一次是否强行启动
            if not ok and not force and "定位未锁定" in msg:
                out["needs_force"] = True
            self._json(out)
        elif parsed.path == "/api/cancel":
            ok, msg = self.bridge.trigger_cancel()
            self._json({"ok": ok, "message": msg})
        elif parsed.path == "/api/switch":
            try:
                direction = int(query.get("dir", ["1"])[0])
            except ValueError:
                direction = 1
            ok, msg = self.bridge.trigger_switch(direction)
            self._json({"ok": ok, "message": msg})
        else:
            self._json({"ok": False, "message": "未知路径"}, 404)


def local_ip():
    """取本机在局域网里的地址，用于在页面上显示。"""
    import socket
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("8.8.8.8", 80))
        return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        s.close()


def main():
    rclpy.init()
    bridge = ControlBridge()

    port = int(bridge.get_parameter("port").value)
    bind = str(bridge.get_parameter("bind_address").value)

    Handler.bridge = bridge
    Handler.host_label = "小车地址 %s:%d" % (local_ip(), port)

    executor = MultiThreadedExecutor()
    executor.add_node(bridge)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    server = ThreadingHTTPServer((bind, port), Handler)
    server.daemon_threads = True

    bridge.get_logger().info("web console on http://%s:%d" % (local_ip(), port))

    stop = threading.Event()

    def _shutdown(_signum, _frame):
        stop.set()

    signal.signal(signal.SIGINT, _shutdown)
    signal.signal(signal.SIGTERM, _shutdown)

    serve_thread = threading.Thread(target=server.serve_forever, daemon=True)
    serve_thread.start()

    try:
        while not stop.is_set():
            time.sleep(0.2)
    except KeyboardInterrupt:
        pass

    bridge.get_logger().info("shutting down web console")
    server.shutdown()
    server.server_close()
    executor.shutdown()
    bridge.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
