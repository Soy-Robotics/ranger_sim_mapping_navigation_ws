# 组件来源与发布核对

本目录是用于 ROS 2 Humble 与 Gazebo Fortress 的源码整理版。以下信息来自原工作空间随附说明、源文件与包清单。请在公开仓库之前确认已有对外分发授权。未在顶层指定覆盖全部代码、网格和数据的许可证。

| 组件 | 来源、修改与待确认事项 |
|---|---|
| Ranger Mini V3 底盘 | [AgileX 官方仿真模型，固定版本](https://github.com/agilexrobotics/ugv_gazebo_sim/tree/49e93b4b936f33880f92102d9a1f0d8a8552efd5/ranger_mini/ranger_mini_v3)。保留底盘几何、关节与 DAE，调整 ROS 控制、碰撞和传感器定义。核对上游模型和网格的再分发条件。 |
| 上装及自回波数据 | 上装和雷达的 STEP 及仿真网格保存在 `soyai_description/stp` 和 `soyai_description/meshes`。自回波样本由模型与雷达标定几何生成。详见 [装配说明](soyai_description/README.md) 与 [过滤数据来源](src/ranger_upper_self_filter/README.md)。确认上装设计、衍生网格和标定衍生数据可以对外发布。 |
| Ouster OS1-128 Rev8 | [Ouster 原厂 CAD](https://data.ouster.io/downloads/sensor-cad-models/sensor-cad-rev8-os1.zip) 去掉辅助视场和另配底板，统一坐标系并导出 STL。原始压缩包 SHA-256 为 `aff6c538f809491ee2aa4d9885da5b21cf794c458f82db24dcf0afb9c07a7c83`。对外分发前核对原厂授权。 |
| RoboSense Fairy | 按[厂家规格](https://www.robosense.cn/IncrementalComponents/Fairy)制作简化模型。[插件](src/robosense_fairy_sim/README.md)按公开扫描参数编写，话题与 IMU 变换参考 Lodi 的实车配置。 |
| FAST-LIO | [hku-mars/FAST_LIO 的 ROS2 分支，cc3c9e8](https://github.com/hku-mars/FAST_LIO/tree/cc3c9e8b1469b33b8072764d6db2348ed6dc597f)。使用上游源码、头文件、构建文件、消息、配置和启动文件。省略演示素材等非运行文件。上游 [LICENSE](src/FAST_LIO/LICENSE) 为 GPL v2 文本，[package.xml](src/FAST_LIO/package.xml) 标注 BSD，需核实差异。 |
| ikd-Tree 与 IKFoM | [ikd-Tree，e2e3f4e](https://github.com/hku-mars/ikd-Tree/tree/e2e3f4e9d3b95a9e66b1ba83dc98d4a05ed8a3c4) 与 FAST-LIO 子模块版本一致。IKFoM 头文件来自同一 FAST-LIO 提交。 |
| Livox 消息 | [Livox 官方消息定义，2144554](https://github.com/Livox-SDK/livox_ros_driver2/tree/21445540f0d100dc86a7e6df312dd70bbdb4afdf/msg) 和 [许可文件](src/livox_ros_driver2/LICENSE.txt)。仿真包生成 FAST-LIO 与 Mid-360 插件使用的两种消息，未包含硬件驱动或 SDK。 |
| Nav2 | 安装 ROS 2 Humble 的 [Navigation2](https://github.com/ros-navigation/navigation2/tree/humble)。启动时读取系统 nav2_bringup 提供的参数文件，仓库不包含 Nav2 控制器源码。 |
| pcd2pgm | [kzm784/pcd2pgm](https://github.com/kzm784/pcd2pgm) 的项目适配版。采用仿真地面高度、障碍范围与点云处理配置。原 [LICENSE](src/pcd2pgm/LICENSE) 为 Apache 2.0 文本，[package.xml](src/pcd2pgm/package.xml) 标注 MIT，需核实差异。 |
| Livox Mid-360 扫描数据 | [Livox-SDK 仿真仓库](https://github.com/Livox-SDK/livox_laser_simulation/tree/1cce1073633a062b92e30243a4c2920e45551bb5)，原始 CSV 与 [MIT 许可](src/livox_mid360_sim/scan_mode/LICENSE) 一同保留。Fortress 插件为本项目实现。 |
| Ouster OS1-128 专用插件 | 本项目实现。安装角度、行偏移和光束原点来自本车保存的元数据，车身遮挡来自项目原有 CAD 测试数据。未包含实车录包。详见[标定说明](src/ouster_os1_sim/config/README.md)。 |
| Rev6 与 Mid-360 | Ouster OS1 Rev6 网格拆自上装，Livox Mid-360 网格来自提供的 mid-360-asm.stp。保留对应的 CAD 文件和仿真网格。对外分发前请核对模型授权。 |
| pointcloud_to_laserscan | 来自工控机现有 ROS 2 源包，保留[原许可](src/pointcloud_to_laserscan/LICENSE)。 |
| 其他 ROS 包与仿真资产 | 保留各包原有声明。场景和示例栅格地图来自本项目。 |

外部依赖包括 ROS 2、Nav2、Gazebo、ros_gz、PCL 等，需在目标系统安装。仓库未捆绑其编译产物。上述出处记录不代替原作者许可或授权文件。
