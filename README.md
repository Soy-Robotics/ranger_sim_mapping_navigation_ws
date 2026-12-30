# 索亚上装导航套件建图与导航

索亚自主设计的导航上装将**工控机、三维激光雷达和 RTK 卫星定位模块**集成在一起，可安装在 Ranger Mini V3 移动底盘上，用于环境建图、自主定位和导航避障。

- **工控机**处理传感器数据，运行建图、定位和路径规划算法，并向底盘发送运动指令。
- **激光雷达**扫描周围环境，生成三维点云，帮助机器人识别墙体、通道和障碍物。默认搭载 Ouster OS1-128 Rev6，也可选配 Ouster OS1-128 Rev8、Livox Mid-360 或 RoboSense Fairy96。
- **RTK 定位模块**在卫星信号良好且有差分数据的室外环境中，为机器人提供高精度位置参考。

[![索亚上装四款雷达装配对比，从左至右为 Ouster OS1-128 Rev6、Rev8、Livox Mid-360 和 RoboSense Fairy96](soyai_description/preview/upper_comparison.png)](soyai_description/preview/upper_comparison.png)

<p align="center">
  <a href="soyai_description/preview/soyai_default.png">
    <img src="soyai_description/preview/soyai_default.png" width="480" alt="Ranger Mini V3 底盘搭载索亚上装和 Ouster OS1-128 Rev6 激光雷达">
  </a>
  <br>
  默认配置 · Ranger Mini V3 底盘 + 索亚上装 + Ouster OS1-128 Rev6
</p>

**本仓库仅用于仿真。** 在 Gazebo 中运行 Ranger Mini V3，用 FAST-LIO 建图，再用 Nav2 定位和导航。四款雷达均有对应的模型、仿真插件和示例地图，无需连接实车、雷达或 RTK。想先看效果，完成第 1 步后直接按第 2 步导航。

**已有 Ouster 彩色点云和 IMU 录制数据？** [`bag_to_gazebo`](src/bag_to_gazebo/README.md) 可以从 ROS 2 bag 自动重建带实景纹理和碰撞体的 Gazebo 室内场景。只做场景重建时，单独编译这个功能包即可。

## Rev8 室内外彩色点云建图成果

使用 Ouster OS1-128 Rev8 激光雷达在室内走廊和室外园区采集数据，生成的 RGB 彩色点云地图采用 3 cm 体素。室内地图展示了双环走廊的布局、转角和中间连接通道，室外地图展示了建筑立面、园区道路、绿化带和地面标线。

以下为实景采集成果，仓库中的 Gazebo 仿真不生成 RGB 彩色点云。点击图片可查看原图。

<table>
  <tr>
    <th width="50%">16 层走廊 · 35 米范围<br>FAST-LIO2 · 2,856,179 个点</th>
    <th width="50%">室外园区 · 100 米范围<br>FAST-LIO2 · 35,089,932 个点</th>
  </tr>
  <tr>
    <td align="center">
      <a href="docs/images/rev8_fastlio2_16f.jpg">
        <img src="docs/images/rev8_fastlio2_16f.jpg" width="450" alt="16 层双环走廊彩色点云地图的俯视图、斜视图和四处通道近景">
      </a>
    </td>
    <td align="center">
      <a href="docs/images/rev8_fastlio2_outdoor_100m.jpg">
        <img src="docs/images/rev8_fastlio2_outdoor_100m.jpg" width="450" alt="室外园区彩色点云地图的俯视图、斜视图、中央建筑、建筑正面、道路和路口">
      </a>
    </td>
  </tr>
</table>

## URDF 模型位置

所有 URDF 和 Xacro 文件都在仓库根目录下的 [`soyai_description/urdf/`](soyai_description/urdf/) 文件夹。按本文默认路径下载后，工控机上的完整路径为 `/home/nvidia/navigation_sim_ws/soyai_description/urdf/`。

整车仿真从 [`soyai.urdf.xacro`](soyai_description/urdf/soyai.urdf.xacro) 加载模型。查看固定配置时，直接打开下表中的 `.urdf` 文件。

| 雷达配置 | 整车模型（底盘、上装和雷达） | 单雷达模型 |
|---|---|---|
| Ouster OS1-128 Rev6（默认） | [`soyai.urdf`](soyai_description/urdf/soyai.urdf) | [`os1.urdf`](soyai_description/urdf/os1.urdf) |
| Ouster OS1-128 Rev8 | [`soyai_rev8.urdf`](soyai_description/urdf/soyai_rev8.urdf) | [`os1_rev8.urdf`](soyai_description/urdf/os1_rev8.urdf) |
| Livox Mid-360 | [`soyai_mid360.urdf`](soyai_description/urdf/soyai_mid360.urdf) | [`mid360.urdf`](soyai_description/urdf/mid360.urdf) |
| RoboSense Fairy96 | [`soyai_fairy.urdf`](soyai_description/urdf/soyai_fairy.urdf) | [`fairy.urdf`](soyai_description/urdf/fairy.urdf) |

另可查看[仅底盘](soyai_description/urdf/ranger_mini_v3.urdf)和[底盘加无雷达上装](soyai_description/urdf/soyai_no_lidar.urdf)。模型引用的三维网格位于 [`soyai_description/meshes/`](soyai_description/meshes/)。

## 1. 下载与编译

使用 Ubuntu 22.04、[ROS 2 Humble Desktop](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) 和 [Gazebo Fortress](https://gazebosim.org/docs/fortress/install_ubuntu/)。在新的 Bash 终端执行以下命令。如果已有同名工作空间，请换一个空目录，并相应调整后续路径。

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install -y git build-essential cmake python3-colcon-common-extensions \
  python3-rosdep python3-dev python3-numpy python3-yaml python3-pil python3-scipy python3-opencv \
  libpcl-dev libeigen3-dev libignition-gazebo6-dev libignition-transport11-dev \
  ros-humble-pcl-ros ros-humble-pcl-conversions ros-humble-ros-gz \
  ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-xacro
git clone https://github.com/Soy-Robotics/soy_navkit_sim.git ~/navigation_sim_ws
cd ~/navigation_sim_ws
test -f /etc/ros/rosdep/sources.list.d/20-default.list || sudo rosdep init
rosdep update
rosdep install --from-paths src soyai_description --ignore-src --rosdistro humble -y
bash scripts/build.sh
```

确认编译汇总中没有失败或中止的包后继续。内存不足时用 `WORKERS=1 JOBS=1 bash scripts/build.sh` 编译。

**每次新开终端都先执行下面两行。** 默认环廊的建图和导航各用两个终端，A 运行仿真，B 下发任务。脚本将仿真限制在本机 ROS 域 100。

```bash
cd ~/navigation_sim_ws
source scripts/env.sh
```

**[1 层大厅与展廊](scenes/floor1/README.md)** 使用独立的单终端入口。关闭已有仿真后，执行 `python3 scripts/floor1/run.py nav` 使用自带地图测试 11 个目标，或执行 `python3 scripts/floor1/run.py all` 先自动建图再导航。两种方式均使用带噪声的 Rev8、IMU 和 FAST-LIO 里程计。脚本将逐站核验 5 厘米目标误差。

### 从录制的 bag 生成 Gazebo 场景（可选）

全仓编译已包含 [`bag_to_gazebo`](src/bag_to_gazebo/README.md)。在已加载环境的终端中，将 `BAG` 改为实际的 ROS 2 bag 目录。默认输入是 `/ouster/points` 上带逐点时间和 RGB 的有序点云，以及 `/ouster/imu` 上的同步 IMU。原始录制需自行提供。

```bash
BAG="$HOME/bags/floor1"
ros2 bag info "$BAG"
ros2 run bag_to_gazebo convert "$BAG" --name floor1_auto --preview
```

无图形桌面时省略 `--preview`。转换成功后，`scenes/floor1_auto/` 中包含 SDF 世界、纹理网格、轨迹、平面图和重建报告。同名目录受保护，重新生成请更换 `--name`。已有场景可直接校验或打开。

```bash
ros2 run bag_to_gazebo preview scenes/floor1_auto --check
ros2 run bag_to_gazebo preview scenes/floor1_auto
```

新场景只包含静态环境。上面的 11 站导航使用仓库自带的 `scenes/floor1/`、配套地图和路线。新录制的场景需单独配置机器人、地图和目标点。详见[独立安装、录制要求、参数与排错](src/bag_to_gazebo/README.md)。

## 2. 切换雷达，使用自带地图导航

**换雷达只需改启动参数，无需修改 URDF 或重新编译。** 先在终端 B 结束当前任务，再在终端 A 按 Ctrl+C，等 Gazebo 和 RViz 退出后重新启动。省略 `--lidar` 时默认安装 Rev6。

**终端 A** 选择一行。未指定地图名时，自动加载该雷达对应的环廊地图。

| 雷达 | 地图 | 启动导航 |
|---|---|---|
| Ouster OS1-128 Rev6（默认） | `os128` | `ros2 run ranger_gazebo demo nav --lidar ouster` |
| Ouster OS1-128 Rev8 | `os128r8` | `ros2 run ranger_gazebo demo nav --lidar ouster_rev8` |
| Livox Mid-360 | `livox01` | `ros2 run ranger_gazebo demo nav --lidar mid360` |
| RoboSense Fairy96 | `fairy96` | `ros2 run ranger_gazebo demo nav --lidar fairy` |

**终端 B** 等 Gazebo 出现车辆、RViz 显示地图后，在默认出生点选择对应的一行。程序会设置初始位姿并依次发送目标。

```bash
# Rev6 地图
ros2 run ranger_gazebo ring_tour --initialize --map-lidar ouster --end 3
# Rev8 地图，完整一圈
ros2 run ranger_gazebo ring_tour --initialize --map-lidar ouster_rev8 --end 8
# Mid-360 地图
ros2 run ranger_gazebo ring_tour --initialize --map-lidar mid360 --end 3
# Fairy96 地图
ros2 run ranger_gazebo ring_tour --initialize --map-lidar fairy --end 3
```

看到 `TOUR_COMPLETE 1 3` 或 `TOUR_COMPLETE 1 8` 表示巡航完成。也可以在 RViz 用 **2D Pose Estimate** 设置初始位置和朝向，确认激光与地图墙体对齐后，用 **Nav2 Goal** 指定目标。

**换雷达但保留原地图时**，`--lidar` 选当前安装的雷达，`--map-lidar` 选建图时的雷达。比如换装 Mid-360 后继续使用 Rev6 的 `os128` 地图，分别运行以下命令。

```bash
# 终端 A
ros2 run ranger_gazebo demo nav os128 --lidar mid360
# 终端 B
ros2 run ranger_gazebo ring_tour --initialize --map-lidar ouster --end 3
```

## 3. 任选一款雷达建图，再用新地图导航

**终端 A** 先关闭已有仿真，再选择一行。每次建图请用新地图名，下文以 Rev8 的 `rev8_new` 为例。

| 雷达 | 启动建图 |
|---|---|
| Ouster OS1-128 Rev6 | `ros2 run ranger_gazebo demo mapping rev6_new --lidar ouster` |
| Ouster OS1-128 Rev8 | `ros2 run ranger_gazebo demo mapping rev8_new --lidar ouster_rev8` |
| Livox Mid-360 | `ros2 run ranger_gazebo demo mapping mid_new --lidar mid360` |
| RoboSense Fairy96 | `ros2 run ranger_gazebo demo mapping fairy_new --lidar fairy` |

**终端 B** 等 RViz 出现点云，启动环廊自动建图。

```bash
ros2 run ranger_gazebo ring_survey
```

看到 `SURVEY_COMPLETE` 后，**保持终端 A 运行**，在 B 保存点云。使用其他雷达时，把下面的 `rev8_new` 全部换成上表中选用的地图名。

```bash
ros2 service call /map_save std_srvs/srv/Trigger '{}'
grep -am1 '^POINTS ' maps/rev8_new.pcd
```

确认 `success=True` 且点数大于零，再到 **终端 A** 按 Ctrl+C。等仿真完全退出，仍在 A 转换地图并启动导航。将 `ouster_rev8` 换成此次要安装的雷达参数。

```bash
ros2 run ranger_gazebo demo convert rev8_new
ros2 run ranger_gazebo demo nav rev8_new --lidar ouster_rev8
```

回到 **终端 B**，按第 2 步选择与建图雷达对应的巡航命令。自动初始化适用于默认环廊出生点，其他场景请在 RViz 手动定位。

保留 `maps/rev8_new.pcd` 和记录建图雷达的 `maps/rev8_new.lidar`，转换时会自动选择投影参数。二维地图保存在 `maps/rev8_new_2d/`，YAML 与 PGM 文件应放在一起。

## 4. 查看模型与检查数据

[整车与雷达模型](soyai_description/README.md) · [三维查看器](soyai_description/preview/soyai_3d.html) · [工控机验证结果](docs/verification.md)

下载仓库后，可用浏览器打开本地的 `soyai_description/preview/soyai_3d.html` 旋转模型和切换雷达。整车模型入口是 [soyai.urdf.xacro](soyai_description/urdf/soyai.urdf.xacro)。要在 RViz 中预览整车，请先关闭仿真，再运行下方命令。可将 `ouster_rev8` 换成第 2 步的其他雷达参数。

```bash
ros2 launch soyai_description display.launch.py lidar:=ouster_rev8
```

整车导航时，在另一个已加载环境的终端运行对应检查。

| 插件说明 | 雷达话题 | 检查命令 |
|---|---|---|
| [OS1 Rev6](src/ouster_os1_sim/README.md) | `/ouster/points` | `python3 scripts/check_os1.py` |
| [OS1 Rev8](src/ouster_os1_sim/REV8.md) | `/ouster/points` | `python3 scripts/check_os1.py --rev8` |
| [Mid-360](src/livox_mid360_sim/README.md) | `/livox/lidar`（CustomMsg） | `python3 scripts/check_livox.py` |
| [Fairy96](src/robosense_fairy_sim/README.md) | `/fairy96/points_raw` | `python3 scripts/check_fairy.py` |

Rev6 采用实车标定数据，Rev8 采用标称扫描角，Fairy96 使用简化外壳。Mid-360 按官方轨迹循环扫描。仿真使用[上游 FAST-LIO](src/FAST_LIO/) 和 Nav2 的 DWB 控制器，未模拟 RTK。
