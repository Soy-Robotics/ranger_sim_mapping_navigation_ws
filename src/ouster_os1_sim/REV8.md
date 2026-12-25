# Ouster OS1-128 Rev8

## 选择雷达

在工作空间根目录执行 `source scripts/env.sh`。每次只启动一种雷达，切换时先按 Ctrl+C。两种版本均使用 `/ouster/points`、`/ouster/imu`、`os_lidar` 和 `os_imu`。

| 参数 | 专用插件 | 地图 | 激光与 IMU |
|---|---|---|---|
| `ouster`（默认） | `libouster_os1_system.so`，Rev6 | `os128` | 原车标定表，10 Hz / 100 Hz |
| `ouster_rev8` | `libouster_os1_rev8_system.so`，Rev8 | `os128r8` | 规格书标称角度，10 Hz / 640 Hz |

```bash
# 三选一
ros2 launch soyai_description display.launch.py lidar:=ouster_rev8
ros2 launch soyai_description lidar_demo.launch.py lidar:=ouster_rev8
ros2 run ranger_gazebo demo nav --lidar ouster_rev8
```

导航时另开终端进入工作空间，加载环境，车辆位于默认环廊出生点时执行下方命令。

```bash
ros2 run ranger_gazebo ring_tour --initialize --map-lidar ouster_rev8 --end 8
```

自行建图用 `ros2 run ranger_gazebo demo mapping rev8_new --lidar ouster_rev8`。按[工作空间 README](../../README.md)第 3 步跑环廊、保存、转换地图。复用不同雷达生成的地图时，`--map-lidar` 对应建图时的雷达。

## 模型来源与安装

- [Ouster 下载页](https://ouster.com/downloads)的 [Rev8 OS1 CAD](https://data.ouster.io/downloads/sensor-cad-models/sensor-cad-rev8-os1.zip)。选用 `700-108702-Rev 8.0 OS Exterior Spec-OS1 BH_04-30-2026A.STEP`，保留本体、标签、散热顶盖和顶盖紧固件。去掉视场辅助体、另配底板和底板紧固件，使用索亚原有支架。
- 原厂坐标变换为 (Z, X, Y)，以底面中心为原点。STEP 用毫米，STL 用米。上装安装位置 (206.88, 0, 311.7079) 毫米。四个安装孔与 Rev6 模型孔中心重合在网格精度范围内。实物螺钉深度和散热要求需按实际安装件复核。
- [Rev8 OS1 规格书](https://data.ouster.io/downloads/datasheets/datasheet-rev8-v4p0-os1.pdf)给出的带顶盖质量为 580 克，标称高度 74.2 毫米。此版官方 CAD 的顶盖最高点为 75.35 毫米，碰撞包络按 CAD 取值，惯量按均匀密度估算。

## 点云和惯导

- 两个系统插件共用射线求交和 ROS 消息代码。Rev8 单回波，1024 × 128，10 Hz，顺时针扫描。规格书标称垂直视场 ±22°。本配置选择 0.3 米近距截止、250 米几何上限和毫米量化。10% 反射率目标的标称探测距离为 90 米，仿真不计算真实的材料探测概率。
- [Ouster 坐标说明](https://docs.ouster.com/sensor-docs/firmware/coordinate-system)中的示例给出雷达原点高度 38.195 毫米，绕 Z 轴旋转 180°，IMU 在设备坐标系为 (−17, 0, 7.645) 毫米。对应 FAST-LIO 平移 (0.017, 0, 0.03055) 米。Gazebo 物理步长 1 毫秒，按仿真时间将 1000 Hz 的 IMU 线性重采样到规格书支持的 640 Hz。
- 没有单台 Rev8 的出厂元数据，`config/rev8_128.csv` 使用等间距仰角、零方位修正、零行移和同心光束近似。保持现有 9 字段 PointCloud2 接口，未模拟原生 RGB、双回波、实物网络协议及多径。更换实机参数后要重新生成遮挡表和外参配置。
- 车身回波来自上装 STL。按默认姿态计算 7,003 个首回波，位姿变更时不要直接沿用。以下命令在仓库根目录重新生成当前标称角度对应的两份数据。

```bash
g++ -O3 -std=c++17 src/ouster_os1_sim/tools/rev8_mask.cpp -o /tmp/soyai_rev8_mask
/tmp/soyai_rev8_mask soyai_description/meshes/upper_no_lidar.stl \
  src/ouster_os1_sim/config/rev8_body.csv src/ranger_upper_self_filter/data/rev8_returns.xyz
```

## 传输与退出

- Rev8 点云和 IMU 发布端采用 ROS 2 Reliable，保留最近 8 帧点云和 1,024 条 IMU。车身过滤、FAST-LIO 转换节点的 Rev8 输入和验证脚本使用匹配的可靠订阅。Rev6 保留原配置。第三方 Best Effort 订阅仍可接收数据，但不保证每条都能收到。
- 仿真辅助节点由主线程处理 SIGINT 和 SIGTERM。收到信号后退出处理循环，再依次释放执行器、节点和 ROS 上下文，重复信号只更新停止标志。
- 单目标超时按仿真时间 300 秒计算，并设 900 秒实际时间上限，避免慢速仿真在环廊长直段提前超时。丢失 Gazebo 状态仍会立即停止。

## 在线检查

启动仿真后另开终端，执行 `source scripts/env.sh`。单雷达使用 `python3 scripts/check_os1.py --rev8 --stand --frames 180`，建图使用 `python3 scripts/check_os1.py --rev8 --mapping`，导航使用 `python3 scripts/check_os1.py --rev8`。见[验证记录](../../docs/verification.md)。

### 整圈连续性检查

加载仿真环境后，在启动导航和下发目标之间运行 `python3 scripts/monitor_rev8.py`。看到 `MONITOR_READY` 后，从另一个终端下发巡航。出现 `TOUR_COMPLETE 1 8` 后先在监测终端按 Ctrl+C，再停止导航。

监测逐条比较原始点云、过滤后点云和 IMU 的消息时间戳，单位为纳秒。两路点云间隔应为 100,000,000，IMU 为 1,562,500。每路从各自首次收到的消息开始统计。丢帧、重复、倒序或间隔异常都使检查失败。三路启停时刻允许略有差别。该检查衡量仿真时钟下的连续性，不能代替墙钟延迟或实物测试。
