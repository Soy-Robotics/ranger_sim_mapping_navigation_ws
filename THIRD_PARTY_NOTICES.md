# 组件来源与发布核对

本目录是用于 ROS 2 Humble 与 Gazebo Fortress 的源码整理版。以下信息来自原工作空间随附说明、源文件与包清单。请在公开仓库之前确认已有对外分发授权。未在顶层指定覆盖全部代码、网格和数据的许可证。

| 组件 | 来源、修改与待确认事项 |
|---|---|
| Ranger Mini V3 底盘 | [AgileX 官方仿真模型，固定版本](https://github.com/agilexrobotics/ugv_gazebo_sim/tree/49e93b4b936f33880f92102d9a1f0d8a8552efd5/ranger_mini/ranger_mini_v3)。保留底盘几何、关节与 DAE，调整 ROS 控制、碰撞和传感器定义。核对上游模型和网格的再分发条件。 |
| 上装及自回波数据 | 项目提供的 STEP 转为 STL，未包含 STEP 原件。自回波样本由模型与雷达标定几何生成。详见 [装配说明](src/ranger_mini_v3_upper_description/README.md) 与 [过滤数据来源](src/ranger_upper_self_filter/README.md)。确认上装设计、衍生网格和标定衍生数据可以对外发布。 |
| FAST-LIO2 | [FAST_LIO](https://github.com/hku-mars/FAST_LIO) 的 ROS 2 适配版，包含 [ikd-Tree](https://github.com/hku-mars/ikd-Tree) 与 [IKFoM](https://github.com/hku-mars/IKFoM) 相关代码。此处保留仿真建图、OS1 配置和 PCD 保存，省略其他传感器示例。原 [LICENSE](src/FAST_LIO/LICENSE) 为 GNU GPL v2 文本，[package.xml](src/FAST_LIO/package.xml) 标注 BSD，需向来源方核实差异并检查各内嵌组件。 |
| pcd2pgm | [kzm784/pcd2pgm](https://github.com/kzm784/pcd2pgm) 的项目适配版。采用仿真地面高度、障碍范围与点云处理配置。原 [LICENSE](src/pcd2pgm/LICENSE) 为 Apache 2.0 文本，[package.xml](src/pcd2pgm/package.xml) 标注 MIT，需核实差异。 |
| 其他 ROS 包与演示资产 | 保留各包的 package.xml、原文件声明。ranger_ros2 仅包含导航辅助部分，仿真行为树移至 ranger_sim_support。场景、首张栅格地图和 README 中演示截帧来自本项目，公开前请确认项目方授权。 |

外部依赖包括 ROS 2、Nav2、Gazebo、ros_gz、PCL 等，需在目标系统安装。仓库未捆绑其编译产物。上述出处记录不代替原作者许可或授权文件。
