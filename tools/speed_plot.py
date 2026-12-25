#!/usr/bin/env python3
"""
=============================================================================
  speed_plot.py  ——  速度环诊断画图工具（纯监听，不动任何代码）
=============================================================================

功能: 同时监听 /cmd_vel（指令速度）和 /odom（实际速度），
      退出时自动生成对比曲线图，保存为 PNG 文件。

用法:
      source /opt/ros/humble/setup.bash
      source install/setup.bash

      # 基本用法（录 60 秒自动停止画图）
      python3 tools/speed_plot.py

      # 手动 Ctrl+C 停止画图
      python3 tools/speed_plot.py -t 0

      # 自定义时长
      python3 tools/speed_plot.py -t 120

      # 指定输出图片路径
      python3 tools/speed_plot.py -o ~/my_speed_report.png

输出:
      一张包含 3 个子图的 PNG 图片：
        图1: 速度曲线（cmd 指令 vs odom 实际）
        图2: 速度偏差（odom - cmd）
        图3: 角速度曲线

依赖:
      pip3 install matplotlib  (如果还没装)

=============================================================================
  图表怎么看 → 速度环诊断教程（见本文件末尾的大段注释，或运行时打印）
=============================================================================
"""

import argparse
import os
import signal
import sys
import time
from collections import deque

import matplotlib
matplotlib.use("Agg")  # 无头模式，不弹窗
import matplotlib.pyplot as plt
import matplotlib.font_manager as fm
from matplotlib.ticker import MultipleLocator, AutoMinorLocator
import numpy as np

# ============================================================
# 🔧 中文字体配置 —— 解决图表中文乱码问题
# ============================================================
# matplotlib 默认字体 (DejaVu Sans) 不包含 CJK 字形，中文会显示为方框。
# 这里显式指定系统可用的中文字体作为 fallback。
# 优先级：文泉驿微米黑 > Noto Sans CJK SC > AR PL UKai CN
def _setup_chinese_font():
    """配置 matplotlib 使用中文字体，解决乱码"""
    # 候选中文字体列表（按优先级排列）
    cjk_candidates = [
        "WenQuanYi Micro Hei",   # 文泉驿微米黑 — 首选
        "Noto Sans CJK SC",      # Google Noto 简体中文
        "AR PL UKai CN",         # AR PL 楷体
        "Noto Sans CJK JP",      # Noto CJK (matplotlib 有时把 SC 误读为 JP)
    ]

    # 检查哪些字体 matploblib 实际可用
    available = {f.name for f in fm.fontManager.ttflist}
    found = [f for f in cjk_candidates if f in available]

    if found:
        # 将找到的中文字体插入 sans-serif 列表最前面
        current = plt.rcParams.get("font.sans-serif", [])
        # 合并去重：中文字体优先
        merged = found + [f for f in current if f not in found]
        plt.rcParams["font.sans-serif"] = merged
        plt.rcParams["font.family"] = "sans-serif"
        # 解决负号 '-' 显示为方块的问题
        plt.rcParams["axes.unicode_minus"] = False
        print(f"[font] 中文字体已配置: {found[0]}")
    else:
        print("[font] ⚠ 未找到中文字体，图表中文可能显示为方框")
        print("       安装中文字体: sudo apt install fonts-wqy-microhei")

_setup_chinese_font()

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


# ============================================================
# 数据记录
# ============================================================
class Recorder(Node):
    def __init__(self):
        super().__init__("speed_plot_recorder")

        self.t0 = None  # 首次收到数据的时间

        # 时间戳（相对秒）
        self.t_cmd = []
        self.t_odom = []

        # 速度值
        self.cmd_v = []     # 指令线速度
        self.cmd_w = []     # 指令角速度
        self.odom_v = []    # 实际线速度
        self.odom_w = []    # 实际角速度

        self.cmd_sub = self.create_subscription(Twist, "/cmd_vel", self._on_cmd, 1)
        self.odom_sub = self.create_subscription(Odometry, "/odom", self._on_odom, 1)

    def _now(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.t0 is None:
            self.t0 = now
        return now - self.t0

    def _on_cmd(self, msg: Twist):
        self.t_cmd.append(self._now())
        self.cmd_v.append(msg.linear.x)
        self.cmd_w.append(msg.angular.z)

    def _on_odom(self, msg: Odometry):
        self.t_odom.append(self._now())
        self.odom_v.append(msg.twist.twist.linear.x)
        self.odom_w.append(msg.twist.twist.angular.z)


# ============================================================
# 画图
# ============================================================
def plot_report(rec: Recorder, out_path: str):
    if not rec.t_cmd or not rec.t_odom:
        print("⚠ 没有录到数据，请确认导航正在运行、/cmd_vel 和 /odom 有数据。")
        return

    print("正在生成图表...")

    # RA 风格配色
    BG = "#F5F5F0"
    CMD_COLOR = "#D55E00"      # 橙红 — 指令
    ODOM_COLOR = "#0072B2"     # 蓝   — 实际
    DEV_COLOR = "#CC3311"      # 深红 — 偏差
    GRID_COLOR = "#CCCCCC"

    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(14, 10), sharex=True)
    fig.patch.set_facecolor(BG)

    # ---- 图1: 速度曲线 ----
    ax1.set_facecolor(BG)
    ax1.plot(rec.t_cmd, rec.cmd_v, color=CMD_COLOR, linewidth=1.2, label="cmd_vel (指令)", alpha=0.9)
    ax1.plot(rec.t_odom, rec.odom_v, color=ODOM_COLOR, linewidth=1.2, label="odom (实际)", alpha=0.9)
    ax1.axhline(y=0, color="#888888", linewidth=0.8, linestyle="--")
    ax1.set_ylabel("线速度 (m/s)", fontsize=12)
    ax1.legend(loc="upper right", fontsize=10)
    # y 轴刻度细分：每 0.25 一个主刻度，上限不超过 2.0
    max_v = max(max(rec.cmd_v), max(rec.odom_v)) if rec.cmd_v and rec.odom_v else 2.0
    min_v = min(min(rec.cmd_v), min(rec.odom_v)) if rec.cmd_v and rec.odom_v else -1.0
    ax1.yaxis.set_major_locator(MultipleLocator(0.25))
    ax1.yaxis.set_minor_locator(AutoMinorLocator(5))  # 每 0.25 再细分成 5 格 = 0.05
    top = min(max_v * 1.15 + 0.1, 2.0) if max_v <= 2.0 else max_v * 1.1
    bottom = min_v * 1.15 - 0.1 if min_v < 0 else -0.1
    ax1.set_ylim(bottom=bottom, top=top)
    ax1.grid(True, color=GRID_COLOR, alpha=0.6)
    ax1.grid(True, which="minor", color=GRID_COLOR, alpha=0.3, linewidth=0.4)
    ax1.set_title("速度环诊断 — cmd_vel(指令) vs odom(实际)", fontsize=14, fontweight="bold")

    # 在图上标记关键区域
    _annotate_regions(ax1, rec)

    # ---- 图2: 速度偏差 ----
    ax2.set_facecolor(BG)
    # 把 cmd 插值到 odom 的时间轴上算偏差
    if len(rec.t_cmd) >= 2 and len(rec.t_odom) >= 2:
        cmd_interp = np.interp(rec.t_odom, rec.t_cmd, rec.cmd_v)
        odom_arr = np.array(rec.odom_v)
        deviation = odom_arr - cmd_interp
        ax2.fill_between(rec.t_odom, 0, deviation, color=DEV_COLOR, alpha=0.15)
        ax2.plot(rec.t_odom, deviation, color=DEV_COLOR, linewidth=1.0)
        ax2.axhline(y=0, color="#888888", linewidth=0.8, linestyle="--")

        # 标注 ±0.10 参考线
        ax2.axhline(y=0.10, color="#999999", linewidth=0.5, linestyle=":")
        ax2.axhline(y=-0.10, color="#999999", linewidth=0.5, linestyle=":")
        ax2.text(rec.t_odom[min(len(rec.t_odom) - 1, 0)], 0.10, " +0.10", fontsize=8, color="#999999", va="bottom")
        ax2.text(rec.t_odom[min(len(rec.t_odom) - 1, 0)], -0.10, " -0.10", fontsize=8, color="#999999", va="top")

        max_dev = max(abs(deviation))
        ax2.set_ylabel(f"偏差 (m/s)\n[ max={max_dev:.2f} ]", fontsize=10)
    else:
        ax2.set_ylabel("偏差 (m/s)", fontsize=12)
    ax2.grid(True, color=GRID_COLOR, alpha=0.6)
    ax2.grid(True, which="minor", color=GRID_COLOR, alpha=0.3, linewidth=0.4)
    ax2.yaxis.set_major_locator(MultipleLocator(0.05))
    ax2.yaxis.set_minor_locator(AutoMinorLocator(5))  # 每 0.05 再细分成 5 格 = 0.01
    ax2.set_title("速度偏差 = odom_实际 − cmd_指令  (正常应 ≤ ±0.10)", fontsize=11)

    # ---- 图3: 角速度 ----
    ax3.set_facecolor(BG)
    ax3.plot(rec.t_cmd, np.degrees(rec.cmd_w), color=CMD_COLOR, linewidth=1.0, label="cmd 角速度", alpha=0.7)
    ax3.plot(rec.t_odom, np.degrees(rec.odom_w), color=ODOM_COLOR, linewidth=1.0, label="odom 角速度", alpha=0.7)
    ax3.axhline(y=0, color="#888888", linewidth=0.8, linestyle="--")
    ax3.set_xlabel("时间 (秒)", fontsize=12)
    ax3.set_ylabel("角速度 (deg/s)", fontsize=10)
    ax3.legend(loc="upper right", fontsize=10)
    ax3.grid(True, color=GRID_COLOR, alpha=0.6)
    ax3.grid(True, which="minor", color=GRID_COLOR, alpha=0.3, linewidth=0.4)
    ax3.yaxis.set_major_locator(MultipleLocator(30))   # 每 30 deg/s 一个主刻度
    ax3.yaxis.set_minor_locator(AutoMinorLocator(3))   # 每 30 deg/s 再细分成 3 格 = 10 deg/s

    plt.tight_layout()
    plt.savefig(out_path, dpi=150, bbox_inches="tight", facecolor=BG)
    print(f"✓ 图表已保存: {out_path}")
    print()


def _annotate_regions(ax, rec: Recorder):
    """在速度曲线上标记倒车段和刹车段"""
    # 找倒车段（cmd < 0）
    in_reverse = False
    reverse_start = None
    for i, (t, v) in enumerate(zip(rec.t_cmd, rec.cmd_v)):
        if v < -0.02 and not in_reverse:
            in_reverse = True
            reverse_start = t
        elif v >= -0.02 and in_reverse:
            if reverse_start is not None and t - reverse_start > 0.3:
                ax.axvspan(reverse_start, t, color="red", alpha=0.06)
            in_reverse = False
            reverse_start = None
    # 收尾
    if in_reverse and reverse_start is not None:
        ax.axvspan(reverse_start, rec.t_cmd[-1], color="red", alpha=0.06)


# ============================================================
# 教程文本
# ============================================================
TUTORIAL = r"""
╔═══════════════════════════════════════════════════════════════════════╗
║                    速度环诊断 — 看图教程                               ║
╠═══════════════════════════════════════════════════════════════════════╣
║                                                                       ║
║  【图1 — 速度曲线】蓝=实际(odom)  橙=指令(cmd_vel)                     ║
║                                                                       ║
║  看 3 个关键特征：                                                     ║
║                                                                       ║
║  ① 蓝线是否跟得上橙线                                                  ║
║     蓝线始终紧贴橙线 → 🟢 跟踪好                                       ║
║     蓝线明显滞后于橙线 → 🟡 可能有延迟（MCU 响应慢/加速度不足）          ║
║     蓝线完全跟不上、差距越来越大 → 🔴 PID 参数有问题                    ║
║                                                                       ║
║  ② 橙线跳变处蓝线是否超调                                              ║
║     蓝线超过橙线再回落 → 超调过大（KP 偏大 或 KI 累积）                 ║
║     蓝线平滑追上橙线、几乎不超 → 🟢 阻尼合适                           ║
║                                                                       ║
║  ③ 橙线归零时蓝线是否立刻归零（刹车）                                   ║
║     橙线=0 后蓝线几乎同时=0 → 🟢 刹车灵敏                              ║
║     橙线=0 后蓝线缓慢下降、>0.5秒 → 🔴 刹车偏软（KI 过大 或 惯性大）    ║
║                                                                       ║
║  —————————————————————————————————————————————————————————————————  ║
║  【图2 — 速度偏差】绿面积 = odom − cmd                                 ║
║                                                                       ║
║  正常范围: 偏差在 ±0.10 以内（两条虚线之间）                            ║
║                                                                       ║
║  偏差持续 > +0.15 → 实际大于指令，有超调风险                           ║
║  偏差持续 < −0.15 → 实际跟不上指令，响应滞后                           ║
║  偏差在 cmd 跳变后出现尖峰 → 瞬态跟踪差，正常但要控制幅度               ║
║                                                                       ║
║  —————————————————————————————————————————————————————————————————  ║
║  【速度环常见问题与对应 PID 调整方向】                                  ║
║                                                                       ║
║  ┌──────────────┬────────────────────┬──────────────────────┐         ║
║  │ 图表表现      │ 可能原因            │ 调整方向             │         ║
║  ├──────────────┼────────────────────┼──────────────────────┤         ║
║  │ 超调大、震荡  │ KP 过大             │ KP ↓ (先降一半试试)  │         ║
║  │ 刹车停不住    │ KI 过大、积分堆积   │ KI ↓ 或在 cmd=0 清零  │         ║
║  │ 始终滞后跟不上 │ KP 太小、KI 太小   │ KP ↑，KI ↑           │         ║
║  │ 抖动/噪声大   │ KD 太大 或 编码器噪声│ KD ↓ 或加低通滤波    │         ║
║  │ 峰值后回落慢  │ 阻尼不足            │ KD ↑                 │         ║
║  └──────────────┴────────────────────┴──────────────────────┘         ║
║                                                                       ║
║  ⚠ 本工具只监听 ROS2 侧数据。实际 PID 整定需要在 MCU 固件中修改。      ║
║    如果 MCU 固件不可改，可通过降低 ros2 侧 accel_limit_per_cycle        ║
║    来缓和指令跳变，让 MCU 的 PID 更容易跟上。                          ║
║                                                                       ║
╚═══════════════════════════════════════════════════════════════════════╝
"""


# ============================================================
# Main
# ============================================================
def main():
    parser = argparse.ArgumentParser(description="速度环诊断画图工具")
    parser.add_argument("-t", "--time", type=float, default=60.0,
                        help="录制时长（秒），0=手动 Ctrl+C 停止 (默认 60)")
    parser.add_argument("-o", "--output", type=str, default="",
                        help="输出图片路径 (默认 speed_report_<时间戳>.png)")
    args = parser.parse_args()

    if not args.output:
        args.output = f"speed_report_{time.strftime('%Y%m%d_%H%M%S')}.png"

    # 打印教程
    print(TUTORIAL)

    rclpy.init(args=sys.argv)

    recorder = Recorder()

    def _shutdown(sig, frame):
        nonlocal recorder
        recorder.destroy_node()
        rclpy.shutdown()

    signal.signal(signal.SIGINT, _shutdown)

    print(f"开始录制 {'(Ctrl+C 停止)' if args.time <= 0 else f'({args.time} 秒)'} ...")
    print("请操作小车走一段（前进 + 倒车 + 刹车），尽量覆盖各种工况。")
    print()

    start = time.time()
    try:
        if args.time > 0:
            end = start + args.time
            while time.time() < end and rclpy.ok():
                rclpy.spin_once(recorder, timeout_sec=0.1)
                elapsed = time.time() - start
                if int(elapsed) % 10 == 0:
                    sys.stdout.write(f"\r  已录制 {elapsed:.0f}s, "
                                     f"cmd {len(recorder.t_cmd)}点, odom {len(recorder.t_odom)}点  ")
                    sys.stdout.flush()
        else:
            rclpy.spin(recorder)
    except KeyboardInterrupt:
        pass
    finally:
        print(f"\r  录制完成: cmd {len(recorder.t_cmd)}点, odom {len(recorder.t_odom)}点  ")
        recorder.destroy_node()
        rclpy.shutdown()

    plot_report(recorder, args.output)


if __name__ == "__main__":
    main()
