# 索亚上装导航套件模型

ROS 2 Humble 模型包。底盘、上装、OS1 Rev6、OS1 Rev8、Mid-360 和 Fairy96 可分别使用。工控机目录为 `~/navigation_sim_ws/soyai_description`，已编译时直接从第二步开始。

[四款雷达上装对比图](preview/upper_comparison.png) · [默认整车装配图（Rev6）](preview/soyai_default.png) · [离线三维查看器](preview/soyai_3d.html)

用 Chrome 或 Edge 打开查看器，切换雷达、旋转和放大安装位。可导出毫米单位的装配 STL，仅供查看，Fairy96 为简化外壳。

## 1. 单独编译

将整个 `soyai_description` 文件夹放在工作空间根目录。使用安装了 ROS 2 Humble Desktop 的 Bash 终端。

```bash
cd ~/navigation_sim_ws
source /opt/ros/humble/setup.bash
sudo apt install ros-humble-xacro ros-humble-joint-state-publisher ros-humble-robot-state-publisher
colcon build --base-paths soyai_description --packages-select soyai_description
```

## 2. 在 RViz 查看

```bash
cd ~/navigation_sim_ws
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export ROS_DOMAIN_ID=100 ROS_LOCALHOST_ONLY=1
ros2 launch soyai_description display.launch.py lidar:=ouster
```

按 Ctrl+C 退出后，替换最后一行中的参数即可换装。请先退出其他发布同名机器人模型的程序。

| 末尾参数 | 显示内容 | 静态 URDF |
|---|---|---|
| `lidar:=ouster`（默认） | 底盘、上装、OS1-128 Rev6 | `urdf/soyai.urdf` |
| `lidar:=ouster_rev8` | 底盘、上装、OS1-128 Rev8 | `urdf/soyai_rev8.urdf` |
| `lidar:=mid360` | 底盘、上装、Mid-360 | `urdf/soyai_mid360.urdf` |
| `lidar:=fairy` | 底盘、上装、Fairy96 | `urdf/soyai_fairy.urdf` |
| `lidar:=none` | 底盘、无雷达上装和支架 | `urdf/soyai_no_lidar.urdf` |
| `upper:=false` | 仅底盘 | `urdf/ranger_mini_v3.urdf` |

主入口为 `urdf/soyai.urdf.xacro`。改动后如需重新导出，在工作空间根目录运行下方命令，再编译。

```bash
xacro soyai_description/urdf/soyai.urdf.xacro lidar:=mid360 -o soyai_description/urdf/soyai_mid360.urdf
```

## 3. 模型文件

| CAD 文件（毫米） | 仿真资源 |
|---|---|
| [ranger_mini_v3.stp.gz](stp/ranger_mini_v3.stp.gz) | 底盘、转向组件、车轮 DAE，保留四个转向关节和四个驱动关节 |
| [upper_no_lidar.stp.gz](stp/upper_no_lidar.stp.gz) | `meshes/upper_no_lidar.stl`，保留底座、紧固件，已移除 OS1 |
| [ouster_os1_rev8.stp](stp/ouster_os1_rev8.stp) | `meshes/ouster_os1_rev8.stl`，含原厂散热顶盖，使用现有支架 |
| [ouster_os1.stp](stp/ouster_os1.stp) | `meshes/ouster_os1.stl`，从上装源文件单独提取 |
| [robosense_fairy.stp](stp/robosense_fairy.stp) | `meshes/robosense_fairy.stl`，按官网尺寸制作的简化外壳 |
| [livox_mid360.stp](stp/livox_mid360.stp) | `meshes/mid360_*.stl`，分为五组 |

底盘和无雷达上装的 STEP 原件采用 gzip 无损压缩。仿真直接使用 meshes 下的网格，无需解压。需要编辑 CAD 时在工作空间根目录执行以下命令，保留原压缩包。

```bash
gzip -dk soyai_description/stp/*.stp.gz
```

CAD 中底盘和 Mid-360 保持原厂坐标。上装及 OS1 已转为前 X、左 Y、上 Z。OS1 装回上装时，底面原点放在 (206.88, 0, 311.7079) 毫米。URDF 用米和弧度，四款雷达共用这个安装位。可用 `lidar_xyz` 和 `lidar_rpy` 调整。质量、惯量、碰撞和扫描均为仿真近似值。

CAD 默认留在源码目录，不影响启动。若需安装到 share，编译命令末尾增加 `--cmake-args -DINSTALL_SOYAI_CAD=ON`。

## 4. 雷达装到其他上装

在机器人的 Xacro 内选其中一组，替换父链接和位姿。可加 `sensors="false"` 关闭 Gazebo 传感器，保留外观。

```xml
<!-- Fairy96 -->
<xacro:include filename="$(find soyai_description)/urdf/robosense_fairy.xacro"/>
<xacro:robosense_fairy parent="base_link" xyz="0 0 0.5" rpy="0 0 0"/>

<!-- OS1 Rev8 -->
<xacro:include filename="$(find soyai_description)/urdf/ouster_os1_rev8.xacro"/>
<xacro:ouster_os1_rev8 parent="base_link" xyz="0 0 0.5" rpy="0 0 0"/>

<!-- OS1 Rev6 -->
<xacro:include filename="$(find soyai_description)/urdf/ouster_os1.xacro"/>
<xacro:ouster_os1 parent="base_link" xyz="0 0 0.5" rpy="0 0 0"/>

<!-- Mid-360 -->
<xacro:include filename="$(find soyai_description)/urdf/livox_mid360.xacro"/>
<xacro:livox_mid360 parent="base_link" xyz="0 0 0.5" rpy="0 0 0"/>
```

## 5. 单独仿真雷达

整车建图、导航、RViz 和单雷达测试共用本包的 Xacro。修改后请在工作空间根目录重新编译。仅预览模型可按第 1 步编译。Gazebo 仿真需按[工作空间说明](../README.md)安装依赖，保留工作空间根目录下的 [`scenes/stand/`](../scenes/stand/) 雷达测试台场景，以及 `src/` 中的三个雷达仿真功能包和 Livox 消息包。

```bash
cd ~/navigation_sim_ws
bash scripts/build.sh
source scripts/env.sh
ros2 launch soyai_description lidar_demo.launch.py lidar:=ouster
```

按 Ctrl+C 退出后，可将 `ouster` 改成 `ouster_rev8`、`mid360` 或 `fairy`。无界面运行时追加 `headless:=true`。另开终端进入同一工作空间并执行 `source scripts/env.sh`，再运行对应检查命令。

| 雷达 | 单雷达入口及静态文件（urdf/） | 检查命令 |
|---|---|---|
| Fairy96 | `fairy.urdf.xacro`、`fairy.urdf` | `python3 scripts/check_fairy.py` |
| OS1 Rev8 | `os1_rev8.urdf.xacro`、`os1_rev8.urdf` | `python3 scripts/check_os1.py --rev8 --stand` |
| OS1 Rev6 | `os1.urdf.xacro`、`os1.urdf` | `python3 scripts/check_os1.py --stand` |
| Mid-360 | `mid360.urdf.xacro`、`mid360.urdf` | `python3 scripts/check_livox.py` |

## 模型来源

底盘 STEP 来自 [SCENG Robotics Ranger Mini 3.0 产品页](https://www.scengrobotics.com/robots/detail/ranger-mini)（内部文件名 RGM2 v2.01.STEP），底盘仿真网格来自 [AgileX 仿真库](https://github.com/agilexrobotics/ugv_gazebo_sim/tree/49e93b4b936f33880f92102d9a1f0d8a8552efd5/ranger_mini/ranger_mini_v3)。OS1 Rev8 来自 [Ouster 官方 CAD](https://data.ouster.io/downloads/sensor-cad-models/sensor-cad-rev8-os1.zip)，详见[装配与仿真说明](../src/ouster_os1_sim/REV8.md)。上装和 OS1 Rev6 源自提供的上装.STEP，Mid-360 源自 mid-360-asm.stp。Fairy 根据[官网外形参数](https://www.robosense.cn/IncrementalComponents/Fairy)建模，直径 75 毫米、高 70 毫米，不含精确孔位与内部零件。对外发布前需核对各模型的分发授权。
