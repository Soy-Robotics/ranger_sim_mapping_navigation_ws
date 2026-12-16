# Gazebo 实时点云、车身过滤与 FAST-LIO

先启动仿真车（默认 ROS_DOMAIN_ID=100）：

```bash
source /opt/ros/humble/setup.bash
source /home/nvidia/navigation_controller_ws_ros2/install/setup.bash
ros2 launch ranger_gazebo gazebo_sim.launch.py
```

另开终端，启动实时点云适配、车身过滤和 FAST-LIO：

```bash
source /opt/ros/humble/setup.bash
source /home/nvidia/navigation_controller_ws_ros2/install/setup.bash
export ROS_DOMAIN_ID=100 ROS_LOCALHOST_ONLY=1
ros2 launch ranger_upper_self_filter mapping_sim.launch.py
```

数据链路：`/ouster/points` → `/sim/ouster/points`（添加 OS1-128 的 ring、逐点 t、reflectivity、ambient、range 字段）→ `/sim/ouster/points_filtered` → FAST-LIO。IMU 使用 `/ouster/imu`，时钟使用 Gazebo 桥接的 `/clock`。

FAST-LIO 配置为 128 线、10 Hz，点时间单位为纳秒，点云与 IMU 均使用仿真时间。仿真雷达与 IMU 安装在同一仿真位姿，因此模拟专用配置使用单位旋转和零平移外参；实车 `os1_128.yaml` 中的工厂外参保持原样。

传感器模型为 OS1-128：1024×128、10 Hz、360°×45°。当前 Gazebo 均匀采样未模拟 Ouster 设备的逐通道非均匀标定角，点时间按方位列均匀合成；适用于仿真链路、时间流和建图流程联调，不替代设备原始数据的精确仿真。
