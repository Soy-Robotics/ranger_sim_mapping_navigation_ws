# Ranger 新上装的 Ouster 自回波过滤

用组合 URDF 的真实可视三角网格作第一命中射线测试，包含上装及底盘。射线使用现场 Ouster OS‑1‑128 标定的 128 个俯仰角、逐线方位修正与光束起点偏移，横向 1024 列，测试场景为平地及四周的墙。将雷达自身 CAD 外壳从交点测试中排除。安装位按 CAD 推断，以底盘原点高度 0.32 m 为基准，光学原点约为 base_link 中 (0.2037, 0, 0.3729) m；os_lidar 相对于车体旋转 180°是基于设备坐标转换和朝向的假设，需现场复核。仿真预测几何遮挡，不包含材料反射率或多径。

标称光束测试有 6,875 束先命中车身，等效量测距离 0.328–0.558 m。复核样本独立重算，模拟安装高度比估算值增加 3 mm、偏航增加 0.4°。数据文件中仅用于离线核验的标签不会发给 ROS 过滤节点。Gazebo 车型可用于查看装配，本包的标定光束测试由网格射线计算，ROS 仿真入口按 10 Hz 发布复核样本。

在工作空间根目录运行：

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select ranger_upper_self_filter
source install/setup.bash
ros2 launch ranger_upper_self_filter simulation.launch.py
```

仿真原始点云和过滤结果分别在 `/sim/ouster/points` 和 `/sim/ouster/points_filtered`。在 RViz 中把固定坐标系设为 `ranger_os1_model_lidar` 即可分别查看两路点云。

实车确认雷达外参后，可以与已有 Ouster 驱动同时运行：

```bash
ros2 launch ranger_upper_self_filter filter.launch.py
```

默认订阅 `/ouster/points`，并将结果发往 `/ouster/points_filtered`。默认输入帧是 `os_lidar`，距离门限为 0.02 m。节点通过 `model_from_input_xyz`（米）、`model_from_input_rpy`（弧度）使实车点云坐标映射到生成掩模所用的雷达坐标。固定房间仿真与实际可回波范围受安装角、反射率及遮挡影响。导航订阅应在实车验证后切换到过滤话题。

过滤通过将匹配点的 XYZ 标为 NaN 保留原始点云的尺寸、时间戳和其他字段。原始话题可继续用于对照。

## Gazebo 复核

使用相同的底盘和上装可视网格，Gazebo Fortress Ogre2 GPU 雷达在 720 × 64 均匀采样下记录到 2,644 个车身点，约 0.293–0.556 m。隐藏车身可视网格的对照组在该距离内为 0。掩模还包含这 2,644 个来自 Gazebo 的标称采样。使用另一个采样分辨率和略微偏移的安装位复核，文件见工作空间的 log/ranger-self-filter/。

实测外参需要覆盖默认值时，可使用 ros2 run ranger_upper_self_filter self_filter --ros-args --params-file <参数文件>，在参数文件中设置 model_from_input_xyz 和 model_from_input_rpy 两个三元组。
