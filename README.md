# Warehouse Inspection Robot · 仓库巡检机器人

<div align="center">

**基于 ROS 2 Humble 的激光 SLAM、定位导航与自主巡检系统**

![ROS 2](https://img.shields.io/badge/ROS%202-Humble-22314E?style=flat-square)
![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04-E95420?style=flat-square)
![Navigation](https://img.shields.io/badge/Navigation-Nav2-2475BC?style=flat-square)
![Simulation](https://img.shields.io/badge/Simulation-Gazebo-FF8C42?style=flat-square)
![Language](https://img.shields.io/badge/Language-C%2B%2B%20%7C%20Python-3776AB?style=flat-square)

[项目概览](#项目概览) · [系统架构](#系统架构) · [快速开始](#快速开始) · [目录结构](#目录结构) · [操作文档](#操作文档)

</div>

## 项目概览

面向仓库通道与固定点位的移动机器人巡检工作区。基于 Origincar 底盘与 ROS 2，将激光雷达、里程计、建图定位、Nav2 路径规划与巡检任务控制整合；支持 Gazebo 仿真、真实机器人部署入口及本机触控面板。

### 核心功能

- **SLAM 建图与地图管理**：基于 SLAM Toolbox，支持地图保存、地图服务器及禁行区域配置。
- **自主定位与导航**：AMCL、Nav2、局部/全局规划及 TF 坐标变换。
- **巡检任务调度**：点位任务、顺序巡检、失败停止与返回起点的实验室巡检流程。
- **仿真验证**：Gazebo 环境、机器人 URDF、传感器与 RViz 可视化。
- **操作界面**：PyQt5 本机触控面板、网页控制界面与部署脚本。
- **扩展组件**：雷达及串口驱动、IMU 标定、二维码/语音接口，以及独立机械臂仿真台。

## 系统架构

```mermaid
flowchart LR
    L[激光雷达] --> S[SLAM / AMCL]
    I[IMU / 底盘里程计] --> S
    S --> N[Nav2 导航]
    M[地图 / 禁行区域] --> N
    U[触控面板 / 巡检任务] --> T[策略控制器]
    T --> N
    N --> C[底盘驱动]
    S --> V[RViz 可视化]
    G[Gazebo 仿真] -.-> I
    G -.-> L
```

实车主要 TF 链：`map → odom_combined → base_footprint → base_link → laser_link`。

## 快速开始

推荐 Ubuntu 22.04、ROS 2 Humble；仿真使用 Gazebo Fortress，导航可视化需要 RViz2。安装 ROS 2、rosdep 和 colcon 后：

```bash
git clone https://github.com/Viscraft1/warehouse-inspection-robot.git
cd warehouse-inspection-robot
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to origincar_bringup origincar_strategy origincar_sim origincar_sim_bypass origincar_nav_standalone
source install/setup.bash
```

### 仿真（建议先验证）

分别在已加载工作区环境的终端执行所需入口；不要重复启动同一套节点。

| 用途 | 命令 |
| --- | --- |
| Gazebo 仿真 | `ros2 launch origincar_bringup sim.launch.py` |
| 仿真在线建图 | `ros2 launch origincar_bringup sim_mapping.launch.py` |
| 仿真定位导航 | `ros2 launch origincar_bringup sim_navigation.launch.py` |
| 导航可视化 | `ros2 launch origincar_bringup sim_view_navigation.launch.py` |

### 实车部署

真实机器人需要匹配的底盘、激光雷达、串口参数和现场地图。公开版不包含实地仓库及实验室地图、巡检点位和现场调试记录，请先在自己的受控测试环境建图，并按现场配置路线与禁行区域。

| 用途 | 命令 |
| --- | --- |
| 启动底盘与传感器 | `ros2 launch origincar_bringup real_robot.launch.py` |
| 在线建图 | `ros2 launch origincar_bringup real_mapping.launch.py` |
| 保存地图 | `ros2 launch origincar_bringup real_save_map.launch.py` |
| 实车导航（需自备地图） | `ros2 launch origincar_bringup real_navigation.launch.py` |
| RViz 导航可视化 | `ros2 launch origincar_bringup real_view_navigation.launch.py` |

实车上电前需清空测试区、准备物理急停、核对传感器与定位；软件停止不能代替物理急停。不得将不同场景的点位、地图和禁行区域混用。

## 目录结构

```text
warehouse-inspection-robot/
├── src/
│   ├── origincar_base/          # 底盘接口与驱动
│   ├── origincar_bringup/       # 实车与仿真统一启动
│   ├── origincar_description/   # URDF 与模型资源
│   ├── origincar_mapping/       # SLAM 与定位
│   ├── origincar_navigation/    # Nav2 配置与导航
│   ├── origincar_strategy/      # 巡检任务与路线调度
│   ├── origincar_sim/          # Gazebo 仿真
│   └── ...                     # 消息、雷达、IMU 等
├── simulation/                 # 仿真、回归测试与机械臂仿真台
├── maps/                       # 示例仿真地图；实车地图需本地配置
├── touchscreen/                # 本机 PyQt5 巡检面板
├── deploy/                     # 部署与网页控制
├── scripts/                    # 工作区启动辅助
├── tools/                      # 工具与固件辅助资源
└── doc/                        # 技术方案与操作手册
```

## 操作文档

- [总体技术路线与系统构成](doc/整体技术路线与系统构成概述.md)
- [操作手册](doc/操作手册.md)
- [导航算法技术方案](doc/导航算法重构技术方案v3.md)
- [代价地图方案](doc/代价地图生成技术方案v2.md)
- [仿真说明](simulation/warehouse/README.md)
- [触控面板说明](touchscreen/README.md)
- [巡检任务说明](src/origincar_strategy/LAB_PATROL.md)
- [机械臂仿真台](simulation/jibot-arm-sim/README.md)

> 原有文档中的现场地图名称及历史调试命令对应本地部署资产；公开版不附带这些现场文件。当前提交进行了文件与静态检查，未在本次整理中重新执行 ROS 2 编译、实车运动或仿真回归。

## 配置与安全

可选的图像识别接口从环境变量 `ARK_API_KEY` 读取密钥。请在本地设置自己的凭据，不要将密钥写入源码、提交 Git 或分享日志。未配置时，该功能需先完成独立配置。

## 项目来源与许可

基于本地 Origincar ROS 2 工作区（源代码基线提交 `2644302`）整理，保留原代码及第三方组件的现有版权和许可证声明。第三方组件请遵循各自的许可。本仓库没有额外声明整体开源许可证。

相关技术文档：[ROS 2 Humble](https://docs.ros.org/en/humble/) · [Nav2](https://github.com/ros-navigation/navigation2) · [TurtleBot3](https://github.com/ROBOTIS-GIT/turtlebot3)。
