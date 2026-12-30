# 1 层大厅与展廊

![Gazebo 中央大厅](preview.png)

## 自动建图和导航

先按[工作空间说明](../../README.md)安装依赖并编译。已有工作空间更新后也需要重新运行 `bash scripts/build.sh`，确保使用本次更新的雷达插件、FAST-LIO 和场景。地图处理另需 `python3-opencv` 和 `python3-scipy`。

在工作空间根目录执行以下命令。请先关闭其他仿真，保持本机 ROS 域 100 空闲。三个模式任选一个，均在一个终端内完成。

```bash
source scripts/env.sh

# 直接使用随仓库提供的地图，依次导航至 11 个目标，最后回到电梯厅
python3 scripts/floor1/run.py nav

# 只执行 18 个途经点的巡检，保存三维点云、二维栅格和激光定位特征
python3 scripts/floor1/run.py mapping

# 完成巡检和地图转换后，重新启动仿真，使用刚生成的地图进行导航
python3 scripts/floor1/run.py all
```

默认打开 Gazebo 和 RViz，任务结束后自动关闭本次启动的进程。加 `--headless` 可不显示窗口。导航任务由脚本下发，运行中请勿用键盘或 RViz 另发控制命令。普通手动模式见下文。

各轮数据分开写入 `runs/floor1/<时间戳>/`。需要复用某次建图结果时，执行 `python3 scripts/floor1/run.py nav --map-dir runs/floor1/<时间戳>/maps/f1nav_2d`，将占位符换为实际目录名。

| 内容 | 位置 |
|---|---|
| FAST-LIO 建图、导航参数 | [lio.yaml](config/lio.yaml)、[lio_nav.yaml](config/lio_nav.yaml) |
| Nav2 和 RViz | [nav2.yaml](config/nav2.yaml)、[建图视图](config/mapping.rviz)、[导航视图](config/nav.rviz) |
| 巡检与目标 | [建图途经点](config/survey.json) 为平面坐标，单位为米。[导航目标](config/goals.json) 第三列为角度，单位为度 |
| 随仓库提供的地图 | [f1nav_2d](../../maps/f1nav_2d) 内的 YAML、4 厘米 PGM 栅格和 lines.npz 定位特征需配套使用 |
| 新建图输出 | `maps/f1.pcd`、`maps/f1nav_2d/`、`survey_summary.json`，均位于本轮输出目录 |
| 导航记录 | `live/graph.json`、`live/noise.json`、`live/tour.log`、`live/audit.csv` 和 `crosscheck.json` |

### 定位与验收

- 自动入口使用 OS1-128 Rev8，128 × 1024 点，10 Hz，IMU 为 640 Hz。测距白噪声标准差为 `0.00125 + 0.00016 × 距离` 米，线束固定偏差标准差为 2 毫米。IMU 包含白噪声、相关波动、零偏和随机游走。建图和导航分别设置 `RANGER_NOISE_SEED` 为 1230 和 231230。普通入口未设置该变量时保留原噪声模型。
- 建图巡检根据仿真位姿沿已知路线采集。FAST-LIO 用带噪声的点云和原始时间戳 IMU 估计位姿。栅格由扫描回波投影生成，配准使用场景墙面作为先验。启动位置和朝向已知。
- 导航时由 FAST-LIO 提供里程计，扫描与本轮地图匹配校正漂移。Nav2 负责规划与接近，在距目标约 0.5 米内由低速全向控制器精调。导航阶段仅独立记录器订阅 Gazebo 真值。
- 目标误差为车体中心到预设坐标的水平距离。Nav2 必须返回成功，成功时和约 1.25 仿真秒后的地图、真值误差均不得超过 5 厘米。最后 0.5 秒还检查速度和位置稳定性。任一目标失败或证据不足，脚本以非零状态退出。

原始工控机测试建图约 281.76 米，导航约 247.76 米，11 站全部通过，最大停稳真值误差为 1.36 厘米。该结果仅代表一次静态场景仿真。单独使用里程计时全程最大位置偏差约 8.42 厘米。电梯厅出口处车体中心到障碍物的最小采样距离约 0.50 米，导航半径为 0.48 米。

## 静态预览和普通手动模式

在已编译、已加载环境的工作空间中预览静态场景。此命令不加载机器人。

```bash
ros2 run ranger_mapping_test_scene start_scene --view-floor1
```

需要建图时关闭预览，选择未使用的地图名，再启动 Rev8 整车仿真。

```bash
ros2 run ranger_gazebo demo mapping floor1_rev8 --scene floor1 --lidar ouster_rev8
```

在另一已加载相同环境的终端中运行 `ros2 run ranger_gazebo teleop_keyboard`。保存与转换地图后，使用同名地图导航。

```bash
ros2 run ranger_gazebo demo convert floor1_rev8
ros2 run ranger_gazebo demo nav floor1_rev8 --scene floor1 --lidar ouster_rev8
```

本节命令使用通用 demo 流程，不会启动上文的自动精度验收。保存、转换和导航请按工作空间说明分步执行。默认环廊的路线不适用于此场景。

## 采集与建模

使用 Ouster OS1-128 Rev8 的 `rev8_20261229_102046_manual` 录制包及同包 FAST-LIVO2 全景版的回环优化轨迹。原包有 2,450 帧带 RGB 的三维点云和 627,711 条 IMU 消息。跳过时钟或扫描跨度异常帧，按原始帧序号对齐 2,440 个位姿。用点内时间进行运动补偿，按拟合地面校平后绕 Z 轴转 0.0287 rad。初始位置在电梯厅，机器人出生位姿为 `0 0 0.02 0 0 0.0287`。

- `floor1.sdf` 中有 164 个盒体与 20 根圆柱，供物理引擎和激光插件计算碰撞与测距。
- `lobby.obj`、`lobby.mtl` 和 `lobby.png` 共同提供外观。4096 × 4096 纹理由彩色激光点投影生成，部分高处由同包优化点云补充。仿真雷达输出沿用原插件。
- 静态模型覆盖录制路线附近的电梯厅、挑高大厅、东侧大厅、展廊和楼梯口。玻璃、顶部、盆栽、家具和未观测区域采用简化几何或补色。楼梯不通向其他楼层。未重建行人和未进入的房间。
- 原始录制轨迹约 270.8 米。自动建图巡检及导航使用上表中的独立路线。
