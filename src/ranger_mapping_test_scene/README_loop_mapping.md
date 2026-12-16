# 回字形走廊建图场景

场景为 34 m × 28 m 的封闭矩形环形走廊，环道净宽约 7 m，内圈形成封闭中庭；走廊中设有 4 个圆柱障碍和 1 个箱形障碍。车辆出生在南侧走廊，朝东。该场景适合人工遥控绕环建图；FAST-LIO 不做回环闭合，绕一圈后可能出现累计漂移。

## 启动仿真

```
source /opt/ros/humble/setup.bash
source /home/nvidia/navigation_controller_ws_ros2/install/setup.bash
export ROS_DOMAIN_ID=100 ROS_LOCALHOST_ONLY=1
ros2 launch ranger_gazebo gazebo_sim.launch.py
```

## 启动实时过滤和 FAST-LIO

在另一终端运行：

```
source /opt/ros/humble/setup.bash
source /home/nvidia/navigation_controller_ws_ros2/install/setup.bash
export ROS_DOMAIN_ID=100 ROS_LOCALHOST_ONLY=1
mkdir -p /home/nvidia/navigation_controller_ws_ros2/maps
ros2 launch ranger_upper_self_filter mapping_sim.launch.py \
  rviz:=true \
  save_file:=/home/nvidia/navigation_controller_ws_ros2/maps/ring_corridor_3d.pcd \
  map_file:=/home/nvidia/navigation_controller_ws_ros2/maps/ring_corridor_3d.pcd
```

## 驾驶采集地图

在第三个终端启动键盘：

```
source /opt/ros/humble/setup.bash
source /home/nvidia/navigation_controller_ws_ros2/install/setup.bash
export ROS_DOMAIN_ID=100 ROS_LOCALHOST_ONLY=1
RANGER_SIM_SPEED=0.25 ros2 run ranger_gazebo teleop_keyboard
```

从出生位置向前走，遇到走廊拐角时先降速并用键盘转向，沿回字形通道完整绕行。尽量经过障碍物两侧并覆盖内外墙。一次只运行一个键盘节点。结束采集后在 FAST-LIO 终端按 Ctrl+C，等待 PCD 保存完成。

## PCD 转二维占据栅格

```
source /opt/ros/humble/setup.bash
source /home/nvidia/navigation_controller_ws_ros2/install/setup.bash
ros2 launch pcd2pgm pcd2pgm.launch.py \
  pcd_path:=/home/nvidia/navigation_controller_ws_ros2/maps/ring_corridor_3d.pcd \
  output_dir:=/home/nvidia/navigation_controller_ws_ros2/maps/ring_corridor_2d \
  save_map_name:=ring_corridor
```

成功后输出 ring_corridor.pgm 和 ring_corridor.yaml。RViz 的 Map display 或 Nav2 map_server 均可加载 YAML。
