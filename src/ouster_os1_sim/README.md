# Ouster OS1-128 仿真插件

默认 `ouster` 对应 Rev6。Rev8 使用 `ouster_rev8`，详见[模型、参数和使用方法](REV8.md)。以下为 Rev6。

适用于 ROS 2 Humble 和 Gazebo Fortress。插件由本项目实现，使用工控机实车保存的 [128 线标定](config/README.md)。不连接真实雷达，不需要安装实车驱动。

## 整车仿真

请先按[工作空间说明](../../README.md)编译。两个桌面终端都先运行以下命令。

```bash
cd ~/navigation_sim_ws
source scripts/env.sh
```

终端 A 启动导航，等 Gazebo 出现车辆且 RViz 显示地图后再操作终端 B。

```bash
ros2 run ranger_gazebo demo nav os128 --lidar ouster
```

终端 B 初始化定位并依次发送三个目标。仅适用默认环廊且车辆在出生点的情况。

```bash
ros2 run ranger_gazebo ring_tour --initialize --map-lidar ouster --end 3
```

自行建图时，在终端 A 使用 `ros2 run ranger_gazebo demo mapping os128_new --lidar ouster`。在终端 B 运行 `ros2 run ranger_gazebo ring_survey`。看到 `SURVEY_COMPLETE` 后保持 A 运行，在 B 执行 `ros2 service call /map_save std_srvs/srv/Trigger '{}'`。确认保存成功再退出 A，运行 `ros2 run ranger_gazebo demo convert os128_new`，导航时将地图名改为 `os128_new`。

## 单独运行雷达

按[工作空间说明](../../README.md)编译。先停止整车仿真，在终端 A 执行以下命令。

```bash
cd ~/navigation_sim_ws
source scripts/env.sh
ros2 launch soyai_description lidar_demo.launch.py lidar:=ouster
```

终端 B 检查数据。

```bash
cd ~/navigation_sim_ws
source scripts/env.sh
python3 scripts/check_os1.py --stand
```

## 实车接口

| 话题 | 类型 | 坐标系 | 仿真频率 |
|---|---|---|---|
| `/ouster/points` | sensor_msgs/msg/PointCloud2 | os_lidar | 10 Hz |
| `/ouster/imu` | sensor_msgs/msg/Imu | os_imu | 100 Hz |

两个话题使用传感器 QoS（Best Effort）。原始点云按实车驱动的 original 类型输出，宽 1024、高 128，每点 48 字节，每行 49152 字节，小端。有序点云保留无回波位置，XYZ 为 NaN，range 为 0。

| 字段 | 类型 | 字节偏移 |
|---|---|---|
| x、y、z | float32，米 | 0、4、8 |
| intensity | float32 | 16 |
| t | uint32，帧内纳秒 | 20 |
| reflectivity、ring、ambient | uint16 | 24、26、28 |
| range | uint32，毫米 | 32 |

按 [Ouster 几何定义](https://static.ouster.dev/sensor-docs/image_route1/image_route3/sensor_data/sensor-data.html)顺时针逐列发射，考虑每条线的俯仰角、方位修正、15.806 毫米光束起点和行偏移。用相应物理步的位姿计算交点，按实车行偏移重排点云，保留原始采样时间。索亚默认安装位额外比较 6,875 个车身首回波和环境命中距离，取更近的有效回波。

原始话题和 `/ouster/points_filtered` 保留 16 位 ring。上游 FAST-LIO 的点类型使用 8 位 ring，且 IMU 订阅要求 Reliable。建图时 `os1_fastlio` 仅对内部副本恢复列采集顺序、适配 ring 和 IMU QoS。启动文件将 FAST-LIO 重映射到 `/sim/ouster/fastlio` 和 `/sim/ouster/imu_fastlio`。Nav2 使用过滤后点云生成 `/scan` 和 `/scan_localization`。

## 地图转换

转换 OS1 点云时，程序从 FAST-LIO 的二进制 PCD 中筛选靠近标称地面的点，迭代拟合地面并去除离群点，抵消平坦环廊中轻微的建图倾斜。若输入格式不匹配、点数不足或拟合不可靠，则回退到标称地面。二维图按离地 0.10 至 0.84 米投影，使用 5 厘米体素和 3 倍标准差过滤，避免漏掉采样较疏的墙面。

## 验证与限制

整车导航时执行 `python3 scripts/check_os1.py`，整车建图时追加 `--mapping`。可另加 `--reference-bag /path/to/recording.db3` 以只读方式对照包含两个原始话题的实车录包。检查脚本按仿真时间计算频率，桌面实际运行速度与负载有关。

插件支持盒体、圆柱和球体碰撞几何，使用单回波和 0.2 至 120 米量程窗口。强度、反射率、环境光和测距噪声为简化模型，不模拟特定材质、多径、硬件丢包和网络时延。更换安装位置或上装后需重新核对车身遮挡和自回波过滤参数。
