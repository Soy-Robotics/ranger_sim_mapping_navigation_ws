# Ranger Mini V3 四轮四转向仿真控制

本包让 Ranger Mini V3 在 Gazebo Fortress 仿真中动起来，支持键盘遥控与导航节点控制。

## 已完成的工作

1. **关节控制器**：在 URDF/xacro 中为 8 个关节添加了 Gazebo 插件
   - 4 个转向关节(revolute) -> JointPositionController（位置控制）
   - 4 个车轮关节(continuous) -> JointController（速度控制）
2. **运动控制节点** motion_control_node：订阅 /cmd_vel，用四轮独立转向逆运动学算出 4 转向角 + 4 轮速，发布到关节命令话题
3. **桥接** ros_gz_bridge：ROS2 与 Gazebo 双向通信（时钟 /clock、关节状态 /joint_states、8 个关节命令话题）
4. **桥接包安装**：ros-humble-ros-gz-bridge / ros-gz-sim / ros-gz-interfaces（离线 deb 安装）

## 底盘几何（与实车一致）

- 轴距 L = 0.494 m，轮距 W = 0.386 m，轮半径 r = 0.1 m
- 四轮独立转向(Swerve)，支持直行/横移/原地旋转/转弯

## 使用方法

### 启动仿真（含 Gazebo GUI，需在工控机本地终端或有显示器的环境）

```bash
source /opt/ros/humble/setup.bash
source ~/navigation_controller_ws_ros2/install/setup.bash
ros2 launch ranger_gazebo gazebo_sim.launch.py
```

默认使用独立 ROS 域 `100`，并限制在工控机本机通信。仿真控制器、关节状态、Gazebo 时钟均在此域。

### 键盘遥控

```bash
# 新终端
source /opt/ros/humble/setup.bash
ros2 run ranger_gazebo teleop_keyboard
```

### 发速度指令测试

```bash
# 前进 0.5 m/s
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.5}}'

# 原地旋转 0.5 rad/s
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist '{angular: {z: 0.5}}'

# 横移 0.3 m/s
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist '{linear: {y: 0.3}}'
```

### 查看关节状态

```bash
ros2 topic echo /joint_states
```

## 关节命令话题

| 关节 | 话题 | 类型 |
|---|---|---|
| 转向(4个) | /model/ranger_mini_v3_upper/joint/{fl,fr,rl,rr}_steering_joint/cmd_pos | Float64 (rad) |
| 车轮(4个) | /model/ranger_mini_v3_upper/joint/{fl,fr,rl,rr}_wheel/cmd_vel | Float64 (rad/s) |

## 已修改/新增的文件

- `src/ranger_mini_v3_upper_description/urdf/ranger_mini_v3_upper.urdf` — 追加 8 个关节控制器插件 + JointStatePublisher
- `src/ranger_mini_v3_upper_description/urdf/ranger_mini_v3_upper.urdf.xacro` — 同上（可调参数版）
- `src/ranger_mini_v3_upper_description/urdf/ranger_mini_v3_upper.urdf.xacro.bak` — 原始备份
- `src/ranger_gazebo/` — 新增仿真控制包（控制节点 + launch + 桥接配置）
