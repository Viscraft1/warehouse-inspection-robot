# labmap 实车五点巡检

仅适用于 labmap 对应实验室。依次执行已保存的 1→2→3→4→5，最后返回
`maps/real/labmap_start_pose.yaml` 中的位置和车头角度，单次运行，不循环。
返程也由 Nav2 规划，不是倒车沿原路返回；失败时停车，不强行返程。

## 1. 启动导航（小车 SSH，终端一）

先用 Ctrl+C 关闭已有仿真、旧地图服务、定位和导航启动终端，不能重复启动。
不要使用仿真域 84 启动实车。

```bash
source /root/digua/scripts/setup_env.bash
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
ros2 launch origincar_bringup lab_navigation.launch.py
```

默认前进上限 0.24 m/s。启动后保持小车静止至少 10 秒，等 IMU 校零。
此命令启动底盘、雷达、定位和导航，但不发运动目标。labmap 自动从
`maps/real/labmap_start_pose.yaml` 设置 AMCL 初始位置和朝向。
不启用相机。电脑端 RViz 使用相同 domain 0、localhost-only 0，地图订阅
`/map`，Reliable / Transient Local。

## 2. 人工定位和短距离验证

每次启动前，将实车放在保存的固定起点，并保持相同车头方向。启动后确认
激光与地图墙线重合；正常时不需要点 **2D Pose Estimate**。如果车被搬动或
激光不贴图，必须用 **2D Pose Estimate** 重新设置真实位置和朝向。
自动初始化不会判断实车是否真的在起点，不能只靠坐标轴或截图判断定位正确。
先在空旷区域手动发一个短距离 Goal 验证低速直行，随后回到保存起点并停稳。
若激光错位或明显摆头，Cancel 并停止测试，必要时物理断电。

## 3. 检查（小车 SSH，终端二）

```bash
source /root/digua/scripts/setup_env.bash
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
ros2 run origincar_strategy lab_patrol --check
```

仅检查，不发布目标或速度。要求地图内容匹配 labmap、激光/里程计/TF 新鲜、
AMCL 协方差正常、Nav2 active，且小车停在保存起点 0.30 m 内、朝向偏差
0.35 rad（约 20°）内。检查不能代替人眼确认激光贴图或环境安全。

导航节点启动中会等待其 active（每个节点最多 60 秒），不会因首次查询为
inactive 就立即退出。超时会显示具体状态或查询超时，请检查终端一的启动日志。

## 4. 执行一次巡检

确认通道无人、激光贴图且操作员在旁可随时物理停车后，在终端二运行：

```bash
ros2 run origincar_strategy lab_patrol --execute
```

只有 `--execute` 会发运动目标。使用 NavigateThroughPoses 连续经过直线路段的点，
仅在路线方向折返处分段，当前顺序为 [1,2] → [3] → [4,5] → [起点]。
第 1、4 点不再独立停车、等待到达或校正指定朝向；经过判定半径 0.20 m。
第 2、3、5 点需要掉头，仍会减速停车，但不再额外校正原巡检朝向或添加等待。
只有最后起点保留保存的最终车头角度。不能把整条折返闭环当作一条普通前进路径。
转弯、避障和恢复仍可能减速或停车，
不会为了不停顿而关闭碰撞检测。终端显示剩余点数。
任何导航失败、传感器/TF 中断或超时（每段每个位姿预算 180 秒），取消任务，
不另发返程。
Ctrl+C 请求取消当前任务并发送零速度；若提示 STOP NOT CONFIRMED 或仍在运动，
立即物理停车。网络断开、进程强杀或掉电时软件不能保证停车，必须现场监护。

最后位置/角度受定位和 Nav2 容差影响（当前 0.10 m / 0.10 rad），不是精确复位。
首次验证连续巡检需现场监护。若需要低速排查，启动时可指定 `speed:=0.10`。

## 仅仿真

先启动 labmap 仿真，在另一 SSH 终端：

```bash
source /root/digua/scripts/setup_env.bash
ROS_DOMAIN_ID=84 ROS_LOCALHOST_ONLY=1 ros2 run origincar_strategy lab_patrol --sim --check
ROS_DOMAIN_ID=84 ROS_LOCALHOST_ONLY=1 ros2 run origincar_strategy lab_patrol --sim --execute
```

仿真与实车命令不能混用，不要删除域隔离检查。
