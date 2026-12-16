# Ranger 高速直道测试场景

- 场地：80 m 长、20 m 宽，四周有实体墙；中央无障碍。
- 起点：机器人位于 x=-34 m、y=0 m，朝向 +x。
- 默认启动：`ros2 launch ranger_gazebo gazebo_sim.launch.py`。
- 原室内场景：`ros2 launch ranger_gazebo gazebo_sim.launch.py scene:=mapping_test`。
- ROS 域：100，本机通信。命令 `/cmd_vel`；仿真模型位姿 `/model/ranger_mini_v3_upper/pose`。
- 键盘控制：`RANGER_SIM_SPEED=2.0 ros2 run ranger_gazebo teleop_keyboard`，需保持按键，每次测试只运行一个键盘节点。
- 控制器线速度上限 2 m/s，角速度上限 1 rad/s。0.1 m 轮半径对应 20 rad/s 车轮角速度。
- 当前加减速限制 0.35 m/s²，因此 2 m/s 停车仍需要约 5.7 m 理想制动距离；请提前松键。
- 仿真高速测试有横向漂移，高速行驶时应监看位姿并在较低速度先熟悉操控。
