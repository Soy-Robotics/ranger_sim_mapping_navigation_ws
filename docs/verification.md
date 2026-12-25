# 四款雷达的环廊仿真记录

四款雷达分别完成 FAST-LIO 环廊建图和二维地图转换。下表记录工控机上实际完成的 Nav2 目标数。四张地图的 8 个预设目标均通过栅格连通性检查。

| 雷达 | 地图与轨迹 | 实跑目标 | 记录摘录 |
|---|---|---|---|
| OS1-128 Rev6 | [os128](verification/os128.svg) | 3/3 | [导航结果](verification/os128.txt) |
| OS1-128 Rev8 | [os128r8](verification/os128r8.svg) | 8/8 | [导航结果](verification/os128r8.txt) |
| Mid-360 | [livox01](verification/livox01.svg) | 3/3 | [导航结果](verification/livox01.txt) |
| Fairy96 | [fairy96](verification/fairy96.svg) | 3/3 | [导航结果](verification/fairy96.txt) |

Rev8 图中显示整圈 AMCL 定位轨迹。其余三张图中的曲线是建图轨迹，编号标记导航测试的目标，均位于第一段走廊。日志中 START 是地图坐标，RESULT 是 Gazebo 世界坐标，状态码 4 表示成功。

Rev8 全程监测收到 3,880 帧原始点云、3,880 帧过滤后点云和 248,323 条 IMU 数据，时间戳连续。其他型号未执行同等时长的连续性测试。

## 在编译后的工作空间复查

```bash
source scripts/env.sh
python3 scripts/check_assets.py
python3 scripts/check_ring.py os128 os128r8 livox01 fairy96
python3 -m pytest -q src/ranger_gazebo/test
```

按[主页面](../README.md)第 2 步启动对应的仿真和巡航。需复查 Rev8 时间戳时，按[连续性检查说明](../src/ouster_os1_sim/REV8.md#整圈连续性检查)启动监测。
