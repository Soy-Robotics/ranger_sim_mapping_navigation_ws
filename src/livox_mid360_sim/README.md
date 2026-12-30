# Livox Mid-360 仿真插件

本项目为 ROS 2 Humble 和 Gazebo Fortress 编写的 C++ 系统插件。使用 [Livox 官方仿真包的 mid360.csv](https://github.com/Livox-SDK/livox_laser_simulation/blob/1cce1073633a062b92e30243a4c2920e45551bb5/scan_mode/mid360.csv) 及其[许可](scan_mode/LICENSE)。官方仿真包面向 Gazebo Classic，本实现直接在 Fortress 中计算射线与场景碰撞体的交点。无需真实雷达、Livox SDK 或网口。

## 工作方式

- 按 CSV 顺序读取方位角和天顶角。第 1 列为序号。按[设备标称点频](https://www.livoxtech.com/mid-360/specs)每秒发射 200,000 条射线，帧间连续推进，800,000 条方向用完后从头循环。
- 当前世界的物理步长为 1 毫秒。每步使用当时的传感器和障碍物位姿。每帧 100 毫秒，保留首个有效回波。空旷处无回波，实际点数可小于 20,000。
- `/livox/lidar` 直接发布 `livox_ros_driver2/msg/CustomMsg`。点坐标单位为米，原点是 `mid360_lidar`。帧基准使用仿真时钟，`header.stamp` 与 `timebase` 相同，`offset_time` 单位为纳秒，步长 5,000。四线顺序编号 0 到 3，`point_num` 等于有效点数。
- `/livox/imu` 来自 Gazebo IMU，经 ROS 桥接发布。FAST-LIO 使用 `lidar_type=1`、`scan_line=4`，直接消费 CustomMsg。导航单独启动 `custom_to_cloud`，输出 XYZ 点云到 `/livox/points_filtered`。
- 安装时通过 ament 环境钩子设置 `IGN_GAZEBO_SYSTEM_PLUGIN_PATH`。

## 整车仿真

按[工作空间说明](../../README.md)编译后，在工作空间根目录执行 `source scripts/env.sh`，再选择一条命令。

```bash
ros2 run ranger_gazebo demo mapping mid_new --lidar mid360  # 新建地图
ros2 run ranger_gazebo demo nav livox01 --lidar mid360      # 使用已有地图
```

另开终端进入同一工作空间，执行 `source scripts/env.sh` 和 `python3 scripts/check_livox.py`，从在线点云中抽样比对 CSV 方向并验证时间、线号和帧序列。

## 适用范围

插件支持盒体、圆柱和球体，忽略车体自身及不支持的碰撞几何。自建场景需要用这些形状设置 collision，单独的 visual 网格不会产生回波。默认量程 0.1 至 40 米。反射率固定为 90，tag 为 0x10，雷达 ID 为 0。未模拟材质、遮光多径、传输丢包和硬件时钟抖动。此仿真可验证 ROS 接口和算法链路，不能替代实车标定。

原始轨迹 SHA-256 为 `aa1fc08b6a4400608dbd6ee832b7ea3a9c3c37197e734f60f58fe5abf762269a`。
