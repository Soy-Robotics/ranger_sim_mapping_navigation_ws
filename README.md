# 索亚上装导航套件建图与导航

索亚自主设计的导航上装将**工控机、三维激光雷达和 RTK 卫星定位模块**集成在一起，可安装在 Ranger Mini V3 移动底盘上，用于环境建图、自主定位和导航避障。

- **工控机**处理传感器数据，运行建图、定位和路径规划算法，并向底盘发送运动指令。
- **激光雷达**扫描周围环境，生成三维点云，帮助机器人识别墙体、通道和障碍物。默认搭载 Ouster OS1-128 Rev6，也可选配 Ouster OS1-128 Rev8、Livox Mid-360 或 RoboSense Fairy96。
- **RTK 定位模块**在卫星信号良好且有差分数据的室外环境中，为机器人提供高精度位置参考。

[![索亚上装四款雷达装配对比，从左至右为 Ouster OS1-128 Rev6、Rev8、Livox Mid-360 和 RoboSense Fairy96](docs/images/lidar_comparison.png)](docs/images/lidar_comparison.png)

**本仓库仅用于仿真。** 示例采用 Ranger Mini V3 底盘和 Ouster OS1-128 雷达，在 Gazebo 中用 FAST-LIO 建图，再用 Nav2 定位和导航，无需接入 RTK。想先看导航效果，完成第 1 步后可直接使用第 4 步的示例地图。

## 1. 下载与编译

使用 Ubuntu 22.04 桌面版，先安装 [ROS 2 Humble Desktop](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) 和 [Gazebo Fortress](https://gazebosim.org/docs/fortress/install_ubuntu/)。打开 Bash 终端 A。

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install -y git build-essential cmake python3-colcon-common-extensions \
  python3-rosdep python3-dev python3-numpy python3-yaml python3-pil \
  libpcl-dev libeigen3-dev ros-humble-pcl-ros ros-humble-pcl-conversions \
  ros-humble-ros-gz ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-pointcloud-to-laserscan
git clone https://github.com/Soy-Robotics/ranger_sim_mapping_navigation_ws.git ~/soy_nav_ws
cd ~/soy_nav_ws
test -f /etc/ros/rosdep/sources.list.d/20-default.list || sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro humble -y
bash scripts/build.sh
source scripts/env.sh
```

看到编译汇总中所有包均为 `finished` 后继续。内存不足时用 `WORKERS=1 JOBS=1 bash scripts/build.sh` 重新编译。

**每次新开终端**，先执行以下两行。请使用独立的仿真工作空间，避免加载实车驱动。

```bash
cd ~/soy_nav_ws
source scripts/env.sh
```

## 2. 环廊建图

**终端 A** 启动 Gazebo、RViz 和 FAST-LIO。地图名用 `ring01`，再次建图时请换新名字，并同步修改后续命令。

```bash
ros2 run ranger_gazebo demo mapping ring01
```

**终端 B** 加载环境后，等 RViz 出现点云，再运行以下命令。机器人会沿默认环廊行驶一圈并停车。

```bash
ros2 run ranger_gazebo ring_survey
```

## 3. 保存并生成二维地图

看到 `SURVEY_COMPLETE` 后，**保持终端 A 运行**，在终端 B 保存点云。

```bash
ros2 service call /map_save std_srvs/srv/Trigger "{}"
grep -am1 '^POINTS ' maps/ring01.pcd
```

确认返回 `success=True` 且 `POINTS` 后的点数大于 0，再到终端 A 按 `Ctrl+C` 退出。**直接退出不会保存地图。**

等仿真完全退出，在终端 A 执行转换。

```bash
ros2 run ranger_gazebo demo convert ring01
```

生成的 `maps/ring01_2d/ring01.yaml` 和 `ring01.pgm` 需要放在同一目录。

## 4. 定位与导航

**终端 A** 加载刚生成的地图。若跳过了建图，改用 `ros2 run ranger_gazebo demo nav` 加载自带的环廊地图。两种命令只运行一个。

```bash
ros2 run ranger_gazebo demo nav ring01
```

等 Gazebo 中出现机器人、RViz 中显示地图后，选择一种操作方式。

**自动导航**　在终端 B 运行下方命令。它会设置起点，再依次发送 8 个目标。看到 `TOUR_COMPLETE 1 8` 表示完成。仅适用于默认环廊、机器人还在出生点时。

```bash
ros2 run ranger_gazebo ring_tour --initialize --end 8
```

**手动导航**　在 RViz 点击 **2D Pose Estimate**，从地图左下方环廊起点约 `(-0.21, 0.012) m` 向右拖动。等激光点与墙面重合，点击 **Nav2 Goal**，在通道空白处按下鼠标并拖动，箭头指向希望机器人到达时的朝向。

结束时，若自动任务还在运行，先在终端 B 按 `Ctrl+C`，再在终端 A 按 `Ctrl+C`。

## 模型与源码

根目录的 [URDF 文件夹](URDF/) 中有 [URDF 模型](URDF/ranger_mini_v3_upper.urdf) 和 [Xacro 源文件](URDF/ranger_mini_v3_upper.urdf.xacro)。[网格文件](src/ranger_mini_v3_upper_description/meshes) 通过 ROS 包引用。退出仿真后，可运行 `ros2 launch ranger_mini_v3_upper_description display.launch.py` 查看模型。

建图使用 [FAST-LIO 官方 ROS2 源码](src/FAST_LIO)，[雷达和 IMU 参数](src/ranger_upper_self_filter/config/os1_128_filtered.yaml) 单独存放。导航使用 Nav2 Humble 自带的 DWB 控制器和行为树，[仿真启动文件](src/ranger_gazebo/launch/nav2_sim.launch.py) 适配车体半径和定位扫描话题。详见[组件来源](THIRD_PARTY_NOTICES.md)。
