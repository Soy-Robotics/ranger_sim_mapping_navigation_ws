# Ranger Mini V3 环廊建图与自主导航

**ROS 2 Humble · Gazebo Fortress · FAST-LIO2 · Nav2 · 四轮独立转向与驱动**

用一张随仓库提供的环廊地图，启动 Ranger Mini V3 完成 8 点连续导航。也可以从空白场景开始，自动采集点云、生成新地图，再用同一组目标复测停车精度。

![Ranger 在 Gazebo 环廊与 RViz 中连续导航](docs/navigation.png)

> 图为项目演示视频截帧，字幕和版式属于后期制作。下方数据来自仿真测试，不代表实车性能。仓库仅包含仿真所需代码，不包含底盘 CAN 驱动或实车启动入口。

[安装与编译](#build) · [跑通第一圈](#tour) · [建图与换图](#mapping) · [模型](#model) · [测试数据](#results) · [源码目录](#tree) · [常见问题](#faq)

<a id="build"></a>
## 1. 下载与编译

### 环境

| 项目 | 本项目验证环境 |
|---|---|
| 系统 | Ubuntu 22.04，ARM64 工控机，Python 3.10 |
| 仿真 | Gazebo Fortress（Ignition Gazebo 6.18.0），使用 `ign gazebo` |
| ROS | ROS 2 Humble，ros_gz 0.244.27，Nav2 Humble 1.1.20 |
| 显示 | 能运行 Gazebo 和 RViz 的图形会话及 OpenGL 驱动 |
| 依赖来源 | 测试机的 Nav2 与 pointcloud_to_laserscan 为已编译的外部依赖。下方提供 Humble 二进制包安装方式，未在全新 x86 主机验证。 |

### 下载

先安装 [ROS 2 Humble Desktop](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)，使用 Bash。在下方替换 GitHub 账号或组织名。若拿到的是源码压缩包，直接解压并进入包含 `src/` 和 `maps/` 的根目录即可。

```bash
OWNER=YOUR_GITHUB_OWNER
git clone "https://github.com/${OWNER}/ranger-mini-v3-sim.git"
cd ranger-mini-v3-sim
```

### 安装依赖

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install -y build-essential cmake git python3-colcon-common-extensions \
  python3-rosdep python3-dev python3-numpy python3-yaml python3-pil python3-pytest \
  libpcl-dev libeigen3-dev ros-humble-pcl-ros ros-humble-pcl-conversions \
  ros-humble-ros-gz ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-behaviortree-cpp-v3 ros-humble-pointcloud-to-laserscan \
  ros-humble-xacro ros-humble-robot-state-publisher ros-humble-joint-state-publisher \
  ros-humble-rviz2 ros-humble-teleop-twist-keyboard
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro humble -y
ign gazebo --versions
```

确认能看到 Gazebo 6.x。若找不到 `ign gazebo`，请检查 Fortress 的安装，尤其是 `libignition-gazebo6-plugins`、DART 物理引擎与 OGRE 渲染插件。本项目使用 Fortress 的桥接消息和插件名。

### 编译工作空间

```bash
bash scripts/build.sh
source scripts/env.sh
ros2 run ranger_gazebo demo --help
```

构建脚本等价于以下命令。内存紧张时可运行 `WORKERS=1 JOBS=1 bash scripts/build.sh`。请保留 colcon 默认的独立安装布局，程序通过 `install/ranger_gazebo` 反查工作空间下的 `maps/`。

```bash
source /opt/ros/humble/setup.bash
export MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2
colcon build --base-paths src --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release
```

**每个新终端**都先进入仓库根目录，执行 `source scripts/env.sh`。脚本只在当前 shell 加载工作空间并设置 `ROS_DOMAIN_ID=100`、`ROS_LOCALHOST_ONLY=1`、`OPENBLAS_NUM_THREADS=1`。请使用独立终端，避免同时加载实车工作空间或在同一域运行其他控制节点。

<a id="tour"></a>
## 2. 用第一张地图跑通 8 点导航

**终端 A** 启动默认环廊、Gazebo、RViz、AMCL 和 Nav2。示例地图为 [ring_demo_1346.yaml](maps/ring_demo_1346_2d/ring_demo_1346.yaml)，无需下载原始点云。

```bash
source scripts/env.sh
ros2 run ranger_gazebo demo nav --speed 1.5
```

**终端 B** 在场景加载、机器人出现且 AMCL 已启动后运行。初始定位前可能提示正在等待 `map` 变换，脚本会写入起点并等待 Nav2 激活。

```bash
source scripts/env.sh
ros2 run ranger_gazebo ring_tour --initialize --end 8
```

- `--initialize` 用于默认环廊出生点和对应坐标原点。已移动车辆或自定义地图请先在 RViz 设置正确初始位姿，按需修改 [目标表](src/ranger_gazebo/ranger_gazebo/tour.py)。
- 每个点单独执行 `NavigateToPose`，停稳并通过验收后再发送下一点。终端出现 `ACCURACY`、`RESULT` 和最终的 `TOUR_COMPLETE 1 8` 即完成整圈。省略 `--end 8` 默认只跑前 4 点。
- 中途停止先在 B 按 Ctrl+C 取消任务，再在 A 按 Ctrl+C 退出仿真。复测另一档时，重启 A 并将 `--speed 1.5` 改为 `--speed 1.0`，再运行 B。省略速度参数时采用默认巡航配置 0.36 m/s。
- 可在另一个已加载环境的终端运行 `ros2 run ranger_gazebo demo_camera follow` 或 `ros2 run ranger_gazebo demo_camera wide` 切换跟随和全景视角。
- 减少图形负载可在终端 A 命令末尾添加 `--headless --no-rviz`。该模式关闭两个窗口并简化车体视觉网格，GPU 雷达仍需可用的渲染环境。

<a id="mapping"></a>
## 3. 自动建图、保存与加载

![环廊建图演示与实时点云](docs/mapping.png)

先结束上一组仿真。以下命令使用新名字 `ring01`，不要与已有文件重名。至少预留数 GB 磁盘空间和足够内存供点云累计及转换。

**终端 A** 启动 FAST-LIO2 和实时建图画面。

```bash
source scripts/env.sh
ros2 run ranger_gazebo demo mapping ring01
```

**终端 B** 等待点云开始更新，再执行预设环廊巡回路线。脚本使用 Gazebo 模型位姿跟踪预设路线，并检查 FAST-LIO 里程计，建图数据来自模拟激光雷达和 IMU。该功能不做未知场景自主探索。

```bash
source scripts/env.sh
ros2 run ranger_gazebo ring_survey
```

1. 等待 B 输出 `SURVEY_COMPLETE`，再在 A 按一次 Ctrl+C。等待 FAST-LIO 完整退出并写入 `maps/ring01.pcd`，写入期间不要强制结束进程。
2. 在 A 运行下方导航命令。若只有 PCD，程序会先转换并保存 `maps/ring01_2d/ring01.pgm` 和 `ring01.yaml`，再次启动会直接加载现有二维地图。
3. 在 B 再次执行 `ros2 run ranger_gazebo ring_tour --initialize --end 8`。自动初始化和路线假设建图起点、方向、场景与默认环廊一致。

```bash
ros2 run ranger_gazebo demo nav ring01 --speed 1.5
```

也可以分开执行转换和加载。转换命令要求目标目录尚不存在。指定 YAML 时请保留其引用的 PGM。

```bash
# 仅在有 PCD 且还没有对应二维地图时执行
ros2 run ranger_gazebo demo convert ring01
# 按文件路径加载
ros2 run ranger_gazebo demo nav maps/ring01_2d/ring01.yaml --speed 1.0
```

**切换场景**时将 `--scene mapping_test` 或 `--scene high_speed_corridor` 加到 `demo mapping` 或 `demo nav` 命令末尾，更换地图名并匹配对应场景。`ring_survey`、默认初始位姿和 8 个目标点仅供 `loop_corridor` 使用。场景文件见 [worlds](src/ranger_mapping_test_scene/worlds)。

<a id="model"></a>
## 4. 机器人模型与场景参数

[模型描述包](src/ranger_mini_v3_upper_description) 包含 [Xacro 源模型](src/ranger_mini_v3_upper_description/urdf/ranger_mini_v3_upper.urdf.xacro)、[仿真 URDF](src/ranger_mini_v3_upper_description/urdf/ranger_mini_v3_upper.urdf) 和 [DAE / STL 网格](src/ranger_mini_v3_upper_description/meshes)。长度使用米，姿态采用 ROS 右手系，车头为 +X，左侧为 +Y，上方为 +Z。

| 参数 | 配置值及含义 |
|---|---|
| 底盘 | 4 个独立转向关节、4 个驱动轮，支持平移和原地旋转 |
| 轴距 / 轮距 | 0.494 / 0.386 m，四轮转向中心相对 `base_link` 的 x、y 为 ±0.247、±0.193 m |
| 轮胎 | 半径 0.100 m，宽 0.080 m。仿真碰撞体含 16 mm 中央接触带和半径 98 mm 的胎肩 |
| 转向角 | URDF 关节极限 ±2.1 rad，运动控制软件限幅 ±90° |
| 基准高度 | `base_footprint → base_link` 沿 Z 为 0.320 m，默认上装安装面再高 0.025 m |
| 上装 | 包络约 790 × 512 × 390 mm，4 个碰撞包络盒，设定质量 10 kg。质量、质心与惯量为估算值 |
| 激光雷达 | 模拟 OS1-128，1024 × 128，10 Hz，水平 360°、垂直约 45°，距离 0.3–120 m |
| `base_link → os_lidar` | xyz = (0.2037, 0, 0.3729) m，yaw = 180°，相对 `base_footprint` 高 0.6929 m |
| `os_lidar → os_imu` | xyz = (−0.006253, 0.011775, −0.028535) m，yaw = 180°，IMU 100 Hz |
| 默认场景 | 34 × 28 m 地板，Gazebo 出生位姿 (−13.5, −10.5, 0.02) m，车头朝 +X |
| 导航地图 | 722 × 584 像素，0.05 m/像素，地图图像原点 (−4.4, −3.95, 0)。图像边界含留白 |
| 点云投影 | [sim_grid.yaml](src/ranger_gazebo/config/sim_grid.yaml) 中体素边长为 0.10 m，保留距地面 0.10–0.84 m 的障碍物 |

**模型使用方法**

```bash
source scripts/env.sh
# 单独查看可调模型（先退出整套仿真）
ros2 launch ranger_mini_v3_upper_description display.launch.py
# 另行导出当前安装版本的仿真 URDF
ros2 run ranger_mapping_test_scene prepare_scene --urdf > /tmp/ranger_sim.urdf
```

`display.launch.py` 直接加载 Xacro。实际仿真通过 [prepare_scene](src/ranger_mapping_test_scene/scripts/prepare_scene) 生成统一的模型，为 IMU 外参、轮胎接触面和转向增益应用仿真修正，再交给 Gazebo 与 robot_state_publisher。修改 Xacro 后需重新编译、导出 URDF 并保持网格路径可解析。安装参数来自模型与标定配置，未做本轮实物测量。

**坐标与数据流**

- 建图使用 `/ouster/points`、`/ouster/imu`，经点云字段适配和车身自回波过滤后输入 FAST-LIO2，RViz 固定坐标系为 `camera_init`，输出里程计为 `/Odometry`。
- 导航使用 Gazebo 模型位姿生成里程计。AMCL 通过 `/scan_localization` 定位，障碍物处理使用 `/scan`。TF 主链为 `map → odom → base_footprint → base_link → os_lidar → os_imu`。
- `world` 中的出生坐标与 `map` 中的初始定位不同。在默认环廊手动初始化时，可用 RViz 的 **2D Pose Estimate** 从约 (−0.21, 0.012) m 向 +X 拖动，待激光与墙面重合、导航就绪后再用 **Nav2 Goal** 发点。

<a id="results"></a>
## 5. 仿真测试数据

### 环廊建图

首图 `ring_demo_1346` 的巡回建图里程约 86.24 m，回到起点附近时平面距离约 8.4 cm，原始 PCD 含 36,371,284 点，约 1.1 GB。回到起点的距离描述车辆停车位置，不能用作地图绝对精度。仓库仅提供首张二维图，原始 PCD、录像和运行日志不进入版本库。

### 原工作空间双档基准 · 2026-12-21

每档跑一圈。速度根据 Gazebo 位姿里程计和仿真时间计算，取最快连续 5 秒的平均速度。停车偏差按 `map` 下 `base_footprint` 相对目标的定位误差计算。它与外部测量系统得到的真实车体误差有区别。

| 指标 | 1.0 m/s 档 | 1.5 m/s 档 |
|---|---:|---:|
| 通过目标数 | 8/8 | 8/8 |
| 最快连续 5 秒均速 (m/s) | 0.99804 | 1.49885 |
| 整圈里程 (m) | 87.083 | 87.076 |
| 首次规划至末点成功的仿真时间 (s) | 195.68 | 170.44 |
| 最大停车位置偏差 (cm) | 3.0467 | 3.0912 |
| 最大停车航向偏差 (°) | 0.7563 | 0.7728 |
| STOP_SCAN_TF / NO_FRESH_SCAN_TF 次数 | 0 / 0 | 0 / 0 |
| 控制循环未达 20 Hz 警告次数 | 8 | 14 |

验收要求为 **位置 < 5 cm、航向 < 1°**。导航动作成功后等待至少 0.3 s，平移和角速度分别不超过 0.005 m/s 与 0.005 rad/s，连续采样至少 0.5 s，取窗口内各项最大偏差。两档共 416 个停稳样本，逐点数据见 [测试记录](docs/TEST_RESULTS.md)。

### 独立仓库复测

在独立工作空间编译 9 个包后，先验证 FAST-LIO 里程计、短时 PCD 保存和二维图转换。随后使用首图和 `--speed 1.5 --headless --no-rviz` 进行导航。

首次复测第 3 点停车航向偏差 1.0935°，程序按验收条件中止。独立版保留 3.2 cm 的控制器位置容差，将航向容差由 0.8° 收紧至 **0.5°**，角速度采样由 41 增至 **61**。验收阈值未改。重新从起点测试，**8/8 通过**，最大位置偏差 **3.059 cm**，最大航向偏差 **0.4794°**。详见 [逐点 CSV](docs/export_1p5.csv)。

本次日志出现 1 次 `STOP_SCAN_TF`，随后自动恢复，`NO_FRESH_SCAN_TF` 为 0 次，20 Hz 控制循环超期警告 15 次。此轮仅验证 1.5 m/s 档连续到点和停稳精度，未重测 5 秒均速或 1.0 m/s 档。以上是有限次数仿真记录，结果会受定位和计算负载影响。

<a id="tree"></a>
## 6. 源码目录与配置入口

| 位置 | 内容 |
|---|---|
| [ranger_gazebo](src/ranger_gazebo) | 启动入口、运动控制、仿真里程计、建图路线、速度档、停车验收、RViz |
| [ranger_mapping_test_scene](src/ranger_mapping_test_scene) | 三套 SDF 世界、GUI 布局和场景生成脚本 |
| [ranger_mini_v3_upper_description](src/ranger_mini_v3_upper_description) | 底盘与上装、轮组、传感器、URDF、Xacro 与网格 |
| [ranger_upper_self_filter](src/ranger_upper_self_filter) | 点云字段适配、自回波模型与过滤节点 |
| [FAST_LIO](src/FAST_LIO) | ROS 2 FAST-LIO2 仿真建图子集，默认不编译 Livox 支持 |
| [pcd2pgm](src/pcd2pgm) | 点云投影和 PGM/YAML 输出 |
| [ranger_ros2](src/ranger_ros2) | 仿真复用的导航参数、行为树、障碍物扫描和状态检查 |
| [ranger_sim_support](src/ranger_sim_support) | 仿真时钟、地图预览和独立行为树插件 |
| [ranger_dwb_plugins](src/ranger_dwb_plugins) | Ranger 轨迹生成器与运动评分插件 |
| [maps](maps) | 唯一随仓库分发的首张二维地图。新地图默认由 Git 忽略 |

导航参数从 [nav2_real.yaml](src/ranger_ros2/config/nav2_real.yaml) 读取，再由 [nav2_sim.launch.py](src/ranger_gazebo/launch/nav2_sim.launch.py) 和 [speed.py](src/ranger_gazebo/ranger_gazebo/speed.py) 在临时文件中改写。排查参数时请以运行节点为准。可在导航激活后用以下命令查询。

```bash
ros2 param get /controller_server FollowPath.max_speed_xy
ros2 param get /controller_server general_goal_checker.xy_goal_tolerance
ros2 param get /controller_server general_goal_checker.yaw_goal_tolerance
```

### 回归测试

在仓库根目录运行以下命令。Python 用例覆盖模型、地图、速度档和停车验收。C++ 用例验证 DWB 轨迹采样。

```bash
source scripts/env.sh
python3 scripts/check_assets.py
python3 -m pytest -q src/ranger_gazebo/test
colcon test --base-paths src --packages-select ranger_dwb_plugins
colcon test-result --verbose
```

<a id="faq"></a>
## 7. 常见问题

| 现象 | 检查方法 |
|---|---|
| 找不到包或加载到旧版本 | 新开 Bash，确认 `ros2 pkg prefix ranger_gazebo` 指向本仓库的 `install/ranger_gazebo`，不要使用 `--merge-install` |
| 打不开 Gazebo 或点云没有更新 | 检查 `ign gazebo --versions`、图形驱动、显示会话和 `ros2 topic hz /ouster/points`。隐藏窗口仍需 GPU 雷达渲染 |
| 机器人不走，提示等待 TF | 默认场景先执行带 `--initialize` 的命令。检查 `ros2 topic hz /clock`、`ros2 topic hz /scan` 和 `ros2 run tf2_ros tf2_echo map base_footprint`，确认时间和定位正常。保留扫描超时保护 |
| 建图时报告起点或控制源不符 | 只启动默认环廊，保持出生位置，关闭键盘控制与旧导航任务。手动建图使用 `ros2 run ranger_gazebo teleop_keyboard`，不要同时启动巡回脚本 |
| 转图时找不到 PCD 或地图已存在 | 确认 FAST-LIO 已正常退出并写完文件。新建地图请换名称，已有图直接加载 YAML |
| 控制周期警告或航向超差 | 关闭屏幕编码、其他 Gazebo 实例及不必要的窗口，重新从出生点测试。保留 `ACCURACY` 输出和失败点信息，勿把单次成功视为重复性保证 |

## 8. 资产与许可

参见 [第三方来源及授权核对事项](THIRD_PARTY_NOTICES.md)。源文件、上游许可证和模型资产各自保留原有声明。本仓库没有统一授权声明。发布或再分发前需核实相应权利。
