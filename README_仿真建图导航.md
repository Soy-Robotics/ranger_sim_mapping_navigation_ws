# Ranger Mini 3.0 仿真、建图与导航源码包

本包包含可编译源码、回字形与高速走廊 Gazebo 场景、Ranger Mini 3.0 上装 URDF、二维导航地图和本次调试的 Nav2 参数。源码针对工控机 Ubuntu 22.04、ROS 2 Humble 与 Gazebo Fortress 整理。未包含工作空间 build/install/log 产物，也未包含 421 MB 的三维 PCD；三维地图可按下文重新采集生成。

## 内容

- `src/ranger_mini_v3_upper_description`：底盘与 10 kg 上装模型、URDF/xacro 和网格。
- `src/ranger_mapping_test_scene`：回字形走廊、障碍物、高速长通道 Gazebo 场景。
- `src/ranger_gazebo`：Gazebo 启动、ROS-Gazebo 桥接、四轮转向控制、仿真里程计、Nav2 启动及调参。
- `src/ranger_upper_self_filter`：点云车身过滤与仿真建图启动。
- `src/FAST_LIO`：FAST-LIO 建图。
- `src/pcd2pgm`：三维 PCD 转二维占据栅格。
- `src/navigation2`、`src/pointcloud_to_laserscan`：Nav2 和点云转 LaserScan 源码。
- `src/ranger_ros2`、`src/ugv_sdk`：Ranger ROS 2 底盘驱动与 SDK 源码。
- `maps/ring_corridor_2d`：本次导航使用的 PGM/YAML 地图。

## 解压与编译

建议解压到工控机原工作空间路径，使 launch 中的地图路径无需修改：

```bash
mkdir -p /home/nvidia/navigation_controller_ws_ros2
cd /home/nvidia/navigation_controller_ws_ros2
tar -xzf ranger_sim_mapping_navigation_20261216.tar.gz --strip-components=1
```

安装 ROS 依赖并编译：

```bash
source /opt/ros/humble/setup.bash
cd /home/nvidia/navigation_controller_ws_ros2
sudo apt update
sudo apt install -y python3-rosdep python3-colcon-common-extensions
sudo rosdep init 2>/dev/null || true
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

Gazebo Fortress 与 `ros_gz` 桥接需可用。若系统尚未安装，请根据工控机现有 Gazebo Fortress 配置安装 `ros_gz_sim`、`ros_gz_bridge`、`ros_gz_interfaces`，以及 `xacro`、`robot_state_publisher`。

## 启动回字形场景

终端 1，启动 Gazebo、机器人、雷达/IMU 与时钟桥接：

```bash
source /opt/ros/humble/setup.bash
source /home/nvidia/navigation_controller_ws_ros2/install/setup.bash
export ROS_DOMAIN_ID=100 ROS_LOCALHOST_ONLY=1
ros2 launch ranger_gazebo gazebo_sim.launch.py scene:=loop_corridor
```

终端 2，启动 FAST-LIO 实时建图：

```bash
source /opt/ros/humble/setup.bash
source /home/nvidia/navigation_controller_ws_ros2/install/setup.bash
export ROS_DOMAIN_ID=100 ROS_LOCALHOST_ONLY=1
ros2 launch ranger_upper_self_filter mapping_sim.launch.py rviz:=true \
  save_file:=/home/nvidia/navigation_controller_ws_ros2/maps/ring_corridor_3d.pcd \
  map_file:=/home/nvidia/navigation_controller_ws_ros2/maps/ring_corridor_3d.pcd
```

终端 3 启动键盘遥控采集。回字形场景建议低速行驶，完整覆盖通道后在 FAST-LIO 终端按 Ctrl+C 保存 PCD：

```bash
source /opt/ros/humble/setup.bash
source /home/nvidia/navigation_controller_ws_ros2/install/setup.bash
export ROS_DOMAIN_ID=100 ROS_LOCALHOST_ONLY=1
RANGER_SIM_SPEED=0.25 ros2 run ranger_gazebo teleop_keyboard
```

将三维地图转换为二维栅格：

```bash
source /opt/ros/humble/setup.bash
source /home/nvidia/navigation_controller_ws_ros2/install/setup.bash
ros2 launch pcd2pgm pcd2pgm.launch.py \
  pcd_path:=/home/nvidia/navigation_controller_ws_ros2/maps/ring_corridor_3d.pcd \
  output_dir:=/home/nvidia/navigation_controller_ws_ros2/maps/ring_corridor_2d \
  save_map_name:=ring_corridor
```

当前包附带已生成并用于测试的二维地图，重建地图时可备份替换该目录下的 PGM/YAML。

## 启动 Nav2 导航

先启动 Gazebo 回字形场景，再在新终端启动 Nav2：

```bash
source /opt/ros/humble/setup.bash
source /home/nvidia/navigation_controller_ws_ros2/install/setup.bash
export ROS_DOMAIN_ID=100 ROS_LOCALHOST_ONLY=1
ros2 launch ranger_gazebo nav2_sim.launch.py
```

在 RViz 使用 `2D Pose Estimate` 设置小车在地图上的实际位姿，确认 `map -> base_footprint` 正确后，用 `Nav2 Goal` 下发目标。
