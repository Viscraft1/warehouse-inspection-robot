# X5 本机触控巡检面板

## 当前默认：labmap 一键巡检（2026-10-23）

开机及桌面“打开巡检面板”现在进入 `lab_panel.py`，只显示 labmap，不自动启动硬件或运动。
固定路线读取 `maps/real/labmap_patrol_points.yaml`（五个巡检点及最后返程点），
起点及最终朝向读取 `maps/real/labmap_start_pose.yaml`。不再沿用旧仓库地图和路线。

1. 将小车放在保存的固定起点，车头朝向一致，接好底盘和雷达 USB，清空通道。
2. 点击“开始巡检”，在屏幕上确认起点、朝向和现场安全。
3. 面板自动启动 `origincar_bringup lab_navigation.launch.py speed:=0.24`，或等待已有导航就绪，
   不重复启动串口驱动。保持小车静止校零。labmap 的 AMCL 初始位置由 YAML 自动设置。
4. 地图、激光和定位接通后会额外倒计时至少 10 秒。核对红色激光贴图，若不重合，立即点停止，
   不得让程序继续。倒计时结束后自动运行共用的 `lab_patrol --execute`；其起点、生命周期和
   传感器检查仍保留，失败则中止，不会绕过检查强行运动。
5. 执行 1→2→3→4→5→起点，恢复保存朝向并停车。第 1、4 点连续通过；折返点减速掉头。
6. 红色“停止任务”会中止启动倒计时、向巡检进程发送 SIGINT、取消导航目标并持续发送零速度。
   运动授权后的停止需要新鲜里程计和取消确认，未确认前禁止再次开始或关闭面板。
   软件停止不能代替物理急停；网络、系统或硬件故障时必须现场物理停车。

关闭面板不会保留“继续巡检”状态，重开仍为待命。开机启动的仍只是面板。
面板使用 domain 0 / `ROS_LOCALHOST_ONLY=0`，可与同域局域网 RViz 通信，也可本机独立运行。
无需虚拟机、键盘或手敲导航命令。相机、Gazebo 和 RViz 均不会随按钮启动。
日志：`/tmp/digua-touch-navigation.log`、`/tmp/digua-touch-patrol.log`。

## 以下为原仓库面板与历史调试记录（不再是默认屏幕流程）

面向 1024×600 HDMI + USB 触控屏，使用已有 PyQt5、ROS 2 Humble、Nav2。
不需要网页、外部路由器或电脑。`start.sh` 只打开面板，**不会自动启动底盘或巡检**。
实车使用本机 ROS domain 0 / localhost；不会连接 domain 84 的 Gazebo 仿真。

## 使用步骤

1. 接好底盘和雷达 USB，准备可用的物理急停，清空测试区域。
2. 点击“启动导航系统”。仅加载传感器、新地图、AMCL 和标准 Nav2；不是旧的
   Ackermann 路线策略，也不启动相机、Gazebo 或 RViz。
3. 点击“设置小车位置”，先在地图点实际位置，再点车头前方的方向。
   核对橙色小车、朝向和红色激光与实际环境及地图墙壁一致；必要时重新设置。
4. 点击“添加巡检点”，每个点同样先点位置、再点朝向，按想要的巡检顺序添加。
   可放大地图、用滚动条移动视野、撤销末点。粉色为货架禁行区域，附近不允许选点。
5. 点击“保存路线”。在完成现场定位核对后勾选确认，再点“开始巡检”并确认实车运动。
   到达一个点后才发送下一个；任一点失败就停止后续点，不会自动循环或自动返航。
6. “停止任务”取消导航并持续发布零速度，直到再次明确开始；启动新任务需重新确认定位。
   关闭运行中的面板会先停止任务；确认车轮停稳后再次关闭。

首次没有巡检点，不会自行生成或继承旧地图坐标。路线保存在本机
`touchscreen/patrol_points.yaml`，写入采用临时文件加原子替换，并绑定地图和货架掩膜的 SHA256。
这些现场任务数据不自动提交 Git；设置好后可单独备份。代码、地图和说明保存在仓库中。

导航地图固定为 `maps/real/map_20261016_154335.yaml`，保留对应货架 KeepoutFilter、
0.30 m 机器人半径及单次膨胀。实车默认上限 **0.12 m/s / 0.5 rad/s**，不是已验证的实车
巡检速度；Gazebo 原有 0.24 m/s 配置不变。实车启动使用现有 `real_robot.launch.py`，
机械尺寸、轮子、里程计、雷达标定仍需现场验证。
实车 TF 使用现有 EKF 的 `odom_combined`，控制器、定位和速度平滑统一使用该坐标系/里程计；
不会照搬仿真的 `odom` TF 名称。

开始任务要求：新地图内容匹配、激光和里程计持续更新、AMCL/TF 正常、导航服务在线、
小车停稳，以及操作者确认定位。传感器/定位/导航失联时取消当前任务，迟到的目标响应也会取消。
这些检查不能证明定位绝对正确，也不是安全认证。软件停止不能代替硬件急停。
面板/系统崩溃、供电或通信故障时，仍必须依赖底盘安全机制和物理急停。

## 手动启动与开机显示

不使用键盘时：关闭面板后，在实体屏幕桌面**单点“打开巡检面板”图标**即可重新打开。
图标只执行 `systemctl start digua-touchscreen.service`；面板已经运行时不会重启服务，
不会打断任务，也不自动开始巡检。XFCE 桌面图标已设为单击打开（其他桌面图标也适用）。
安装入口（部署时执行一次，要求 X5 原镜像的 sunrise 免密 sudo 权限和本机桌面会话）：

```bash
sudo bash /root/digua/touchscreen/install_desktop.sh
```

安装器不修改 sudoers，仅复用已有的权限，并安装可信桌面/应用菜单入口。
2026-10-19 已验证免密码启动、重复点击保持原进程，操作者确认关闭后可单点桌面图标重新打开。

```bash
bash /root/digua/touchscreen/start.sh
```

现场安装（只让面板开机显示，不让小车自动运动）：

```bash
sudo install -m 644 /root/digua/touchscreen/digua-touchscreen.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now digua-touchscreen.service
```

导航日志：`/tmp/digua-touch-navigation.log`。
面板日志：`journalctl -u digua-touchscreen.service -n 80`。
关闭面板时只停止它自己启动的导航进程，不终止其他 ROS 启动程序。
开机窗口依赖当前板卡 LightDM 的 :0 本机桌面，不使用 VNC 的 :99。

## 不运动的测试

```bash
source /opt/ros/humble/setup.bash
cd /root/digua/touchscreen
python3 -m unittest test_mission
ROS_DOMAIN_ID=85 ROS_LOCALHOST_ONLY=1 QT_QPA_PLATFORM=offscreen python3 -m unittest test_panel
```

界面测试只连接隔离域 85，使用假的导航句柄，不启动任何实车节点。
尚未完成现场巡检前，不应将界面测试通过描述为实车导航验证通过。

2026-10-19 验证：5 项地图/任务/实车配置测试、4 项隔离域 GUI 测试通过；
实车启动文件通过 `ros2 launch --show-args` 解析（不启动节点）。
实体屏幕已显示面板，操作者确认触摸和放大正常。未启动底盘、未下发实车巡检任务；
现场初始定位、巡检点和避障停车仍需完成实车联调。

## labmap 实车慢转校验（2026-10-20）

```bash
source /root/digua/scripts/setup_env.bash
ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=1 ros2 launch origincar_bringup lab_navigation.launch.py
```

启动后的约 5 秒必须保持车身静止，等待 `Gyro calibration complete`。
labmap 先使用 100 个静止样本校准陀螺仪零偏，再关闭互补滤波器的持续零偏学习，
避免匀速慢转被误当成零偏。旧仓库和建图入口的默认配置不变。
若校零期间移动了车身，停车后重启。每次重启后重新标定 `2D Pose Estimate`，
确认激光与地图重合后才发送近距离 `Nav2 Goal`。
2026-10-21 的 labmap 提速实测配置将直行上限提高到 0.24 m/s，保留原来的
0.15 m/s² 加速限制及转弯设置；旧仓库模式不变。`stable-lab-real-20261020`
标记保留已确认的 0.10 m/s 版本。仿真通过不代表此速度已完成实车验证。

labmap 实车固定前视距离改为 0.45 m（原 0.25 m），用于减少提速后的直行频繁纠偏；
仿真及旧仓库配置不变。需要在实车复测直行和窄通道转弯，不能以配置测试通过代替。

实验室采点路线保存在 `maps/real/labmap_patrol_points.yaml`，兼容 `PatrolMap.load()`。
前五点按操作者采集顺序执行，最后一点返回 `labmap_start_pose.yaml` 的位置和朝向。
顺序任务必须逐点确认成功，失败或取消时不得继续返程，不自动循环。
实验室模式到达容差为 0.10 m / 0.10 rad（约 5.7°），普通实验室目标同样使用此容差。
起点文件不自动初始化定位；该路线文件本身不会启动运动，也不是 ROS 启动命令。

纯软件回归测试（不会创建 ROS 节点或驱动电机）：

```bash
source /opt/ros/humble/setup.bash
g++ -std=c++17 /root/digua/touchscreen/test_imu_slow_turn.cpp -I/opt/ros/humble/include -L/opt/ros/humble/lib -Wl,-rpath,/opt/ros/humble/lib -lcomplementary_filter -o /tmp/test_imu_slow_turn
/tmp/test_imu_slow_turn
```

安装版滤波器的测试输入为 16 秒、0.1 rad/s 的匀速慢转，预期约 91.67°；
持续零偏学习开启时输出约 27.50°，关闭时约 91.67°。此测试证明该滤波隐患，
不代替实车转弯、轮胎打滑和定位精度的现场验证。
