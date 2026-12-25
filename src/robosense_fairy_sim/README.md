# RoboSense Fairy96 仿真

适用于 ROS 2 Humble 和 Gazebo Fortress。本项目自编系统插件，无需接入雷达或启动实车驱动。

## 运行

先按[工作空间说明](../../README.md)编译，再在终端中选择一条启动命令。切换前按 Ctrl+C。

```bash
cd ~/navigation_sim_ws
source scripts/env.sh
ros2 launch soyai_description lidar_demo.launch.py lidar:=fairy  # 单雷达
ros2 run ranger_gazebo demo mapping fairy_new --lidar fairy      # 新建地图
ros2 run ranger_gazebo demo nav fairy96 --lidar fairy            # 使用已有地图
```

## 参数和话题

- 采用 [Fairy 官网](https://www.robosense.cn/IncrementalComponents/Fairy)的 96 线版本，水平 360°、垂直 32°，每帧 1440 列，10 Hz。每秒发射 1,382,400 条射线，实际回波数取决于场景。仿真距离窗口 0.2 至 150 米。
- 参考 [RoboSense 解码器](https://github.com/RoboSense-LiDAR/rs_driver/blob/main/src/rs_driver/driver/decoder/decoder_RSFAIRY.hpp)设置组内时间、旋转光心、5 毫米距离量化。按物理步更新车辆和目标位姿。以设备底面为坐标原点，光心高度 45 毫米。
- 话题沿用 Lodi 的 `fairy96_driver.yaml`。实车配置将最大距离截到 50 米，本仿真按官网保留 150 米上限。每帧从首点仿真时刻开始计时。
- 模型和仿真插件分开。整车入口中 `fairy` 固定为 96 线。单独引用 Xacro 宏时可以设置 `channels="48"`，使用 48 线分组和自己的话题前缀，建图配置也需同步修改。

| 话题 | 数据 |
|---|---|
| `/fairy96/points_raw` | PointCloud2，XYZIRT。XYZ、强度为 float32，ring 为 uint16，timestamp 为 float64 秒。保留无效回波的 NaN。 |
| `/fairy96/imu_raw` | Imu，200 Hz，沿用 SDK 原始帧名 fairy96_link |
| `/fairy96/points` | 去除无效及近于 0.5 米的点，保留线号，time 为相对帧首的 float32 秒，供 FAST-LIO 和 Nav2 使用 |
| `/fairy96/imu` | Imu，使用独立的 fairy96_imu_link，供 FAST-LIO 使用 |

## 复核标定

上装坐标系的安装底面中心为 (0.20688, 0, 0.3117079) 米。IMU 在雷达坐标系中的位置为 (0.01365, 0.00782, 0.00492) 米。雷达到 IMU 的刚体变换取自旧 Lodi 工作空间的 `fastlio_fairy96.yaml`，URDF 使用逆变换。更换安装支架后需要重新核对外参。

启动默认环廊建图，保持小车在出生点。另开终端加载环境。

```bash
cd ~/navigation_sim_ws
source scripts/env.sh
python3 scripts/check_fairy.py --calibrate
```

脚本根据地面、西墙、南墙拟合雷达的六自由度位姿，再用 Gazebo 车体位姿换算到上装坐标系，并用静止 IMU 验证重力方向。运行 `ring_survey` 时，另开终端执行 `python3 scripts/check_fairy_turn.py`，在转弯时比较真实仿真位姿、陀螺仪积分与 FAST-LIO 航向变化。普通话题检查可直接执行 `python3 scripts/check_fairy.py`。

## 适用边界

外壳按公开尺寸简化，质量取 0.35 千克。没有单机 DIFOP 角度标定，垂直线束在 ±16° 内等距分布，通道按仰角排序。按单回波、5 毫米标准差的测距噪声和近似强度建模。支持外部盒体、圆柱和球体碰撞几何，忽略本车遮挡、网格碰撞、多径和网络传输。仿真标定无法替代实车标定。
