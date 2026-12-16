Ranger Mini 3.0 仿真、建图与导航

本仓库包含 Ranger Mini 3.0 四轮转向仿真、回字形和高速走廊场景、10 kg 上装模型，以及 ROS 2 Humble 下的实时建图与 Nav2 导航源码和配置。目标运行环境为 Ubuntu 22.04、ROS 2 Humble、Gazebo Fortress。

## 目录内容

- `src/ranger_mini_v3_upper_description`：机器人 URDF/xacro、底盘和上装网格模型。
- `src/ranger_mapping_test_scene`：回字形建图/导航场景及高速直线测试场景。
- `src/ranger_gazebo`：Gazebo 启动、ROS-Gazebo 桥接、四轮转向控制、仿真里程计和 Nav2 配置。
- `src/ranger_upper_self_filter`：雷达点云车身过滤和仿真建图启动文件。
- `src/FAST_LIO`：FAST-LIO 点云建图。
- `src/pcd2pgm`：将三维 PCD 转为二维栅格地图。
- `src/navigation2`、`src/pointcloud_to_laserscan`：Nav2 和点云转 LaserScan 源码。
- `src/ranger_ros2`、`src/ugv_sdk`：Ranger ROS 2 底盘驱动与 SDK 源码。
- `maps/ring_corridor_2d`：随项目提供、用于回字形场景导航的二维地图。

## 1. 下载源码

把下面的 `<GitHub 仓库地址>` 替换为此项目的 HTTPS 或 SSH 克隆地址：

```bash
cd ~
git clone <GitHub 仓库地址> navigation_controller_ws_ros2
cd ~/navigation_controller_ws_ros2
```

如果 GitHub 仓库根目录直接包含 `src/` 和 `maps/`，克隆后无需再移动目录。若 `README.md` 在本项目子目录中，请将该子目录的内容放到工作空间根目录，使其结构为 `~/navigation_controller_ws_ros2/src` 和 `~/navigation_controller_ws_ros2/maps`。

## 2. 安装依赖并编译

先确保系统已安装 ROS 2 Humble 桌面版以及 Gazebo Fortress。安装常用构建工具和 ROS/Gazebo 依赖：

```bash
sudo apt update
sudo apt install -y \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-vcstool \
  ros-humble-xacro \
  ros-humble-robot-state-publisher \
  ros-humble-rviz2 \
  ros-humble-pcl-ros \
  ros-humble-pcl-conversions \
  ros-humble-tf2-ros \
  ros-humble-ros-gz \
  ros-humble-ros-gz-sim \
  ros-humble-ros-gz-bridge \
  ros-humble-ros-gz-interfaces
```

初始化 rosdep（同一台机器只需初始化一次），安装工作空间依赖并从源码构建：

```bash
sudo rosdep init 2>/dev/null || true
rosdep update
source /opt/ros/humble/setup.bash
cd ~/navigation_controller_ws_ros2
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

如果系统已安装 Gazebo Fortress 或相关 `ros_gz` 包，apt 提示包已安装时可继续。编译后每个新终端都要 source ROS 和工作空间环境：

```bash
source /opt/ros/humble/setup.bash
source ~/navigation_controller_ws_ros2/install/setup.bash
export ROS_DOMAIN_ID=100 ROS_LOCALHOST_ONLY=1
```

## 3. 启动 Gazebo 回字形场景

在终端 1 启动 Gazebo、机器人模型、仿真雷达/IMU、时钟和关节状态桥接：

```bash
source /opt/ros/humble/setup.bash
source ~/navigation_controller_ws_ros2/install/setup.bash
export ROS_DOMAIN_ID=100 ROS_LOCALHOST_ONLY=1
ros2 launch ranger_gazebo gazebo_sim.launch.py scene:=loop_corridor
```

默认场景是回字形走廊，内有障碍物。需要测试长直道和较高速度时，使用另一种场景：

```bash
ros2 launch ranger_gazebo gazebo_sim.launch.py scene:=high_speed_corridor
```

高速场景仅用于底盘速度测试；它与仓库附带的回字形二维地图不匹配。建图和导航请使用 `loop_corridor`。

## 4. 实时仿真建图

保持 Gazebo 运行。在终端 2 启动实时点云字段处理、车身过滤和 FAST-LIO：

```bash
source /opt/ros/humble/setup.bash
source ~/navigation_controller_ws_ros2/install/setup.bash
export ROS_DOMAIN_ID=100 ROS_LOCALHOST_ONLY=1
mkdir -p ~/navigation_controller_ws_ros2/maps
ros2 launch ranger_upper_self_filter mapping_sim.launch.py \
  rviz:=true \
  save_file:=/home/nvidia/navigation_controller_ws_ros2/maps/ring_corridor_3d.pcd \
  map_file:=/home/nvidia/navigation_controller_ws_ros2/maps/ring_corridor_3d.pcd
```

如果工作空间不在 `/home/nvidia/navigation_controller_ws_ros2`，将上面两个 PCD 路径改为实际工作空间路径。

终端 3 启动键盘遥控，沿走廊完整行驶并覆盖内外墙。回字形建图建议低速通过拐角：

```bash
source /opt/ros/humble/setup.bash
source ~/navigation_controller_ws_ros2/install/setup.bash
export ROS_DOMAIN_ID=100 ROS_LOCALHOST_ONLY=1
RANGER_SIM_SPEED=0.25 ros2 run ranger_gazebo teleop_keyboard
```

建图完成后，在 FAST-LIO 终端按 `Ctrl+C`，等待 PCD 保存完成。将 PCD 转为二维占据栅格：

```bash
source /opt/ros/humble/setup.bash
source ~/navigation_controller_ws_ros2/install/setup.bash
ros2 launch pcd2pgm pcd2pgm.launch.py \
  pcd_path:=/home/nvidia/navigation_controller_ws_ros2/maps/ring_corridor_3d.pcd \
  output_dir:=/home/nvidia/navigation_controller_ws_ros2/maps/ring_corridor_2d \
  save_map_name:=ring_corridor
```

输出目录应包含 `ring_corridor.pgm` 和 `ring_corridor.yaml`。Nav2 启动文件默认从 `/home/nvidia/navigation_controller_ws_ros2/maps/ring_corridor_2d/ring_corridor.yaml` 加载地图；若使用其他工作空间路径，请修改 `src/ranger_gazebo/launch/nav2_sim.launch.py` 中的 `map_yaml`。

仓库已包含一份生成好的 `maps/ring_corridor_2d` 地图，可直接导航；重新建图后可将新地图复制到该目录。

## 5. 启动 Nav2 仿真导航

Gazebo 回字形场景保持运行。可先确认二维地图 YAML 存在：

```bash
test -f ~/navigation_controller_ws_ros2/maps/ring_corridor_2d/ring_corridor.yaml && echo "map found"
```

在终端 2 启动 Nav2、AMCL、实时雷达过滤和点云转 LaserScan：

```bash
source /opt/ros/humble/setup.bash
source ~/navigation_controller_ws_ros2/install/setup.bash
export ROS_DOMAIN_ID=100 ROS_LOCALHOST_ONLY=1
ros2 launch ranger_gazebo nav2_sim.launch.py
```

在 RViz 中使用 **2D Pose Estimate**，将初始位姿标在地图上小车实际所在的位置并设置朝向。确认 TF 可用：

```bash
ros2 run tf2_ros tf2_echo map base_footprint --ros-args -p use_sim_time:=true
```

然后在 RViz 选择 **Nav2 Goal** 并点击目标点。也可以在新终端用 action 下发目标（坐标需要替换为地图上的可通行位置）：

```bash
source /opt/ros/humble/setup.bash
source ~/navigation_controller_ws_ros2/install/setup.bash
export ROS_DOMAIN_ID=100 ROS_LOCALHOST_ONLY=1
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: -5.0, y: -1.0, z: 0.0}, orientation: {w: 1.0}}}}"
```

查看导航与定位状态：

```bash
ros2 topic echo /amcl_pose --once
ros2 topic echo /scan --once
ros2 action list
```
