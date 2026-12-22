# 索亚上装导航套件模型

URDF 和 Xacro 位于仓库根目录的 [URDF 文件夹](../../URDF/) 中，请保留完整仓库。在根目录运行以下命令单独查看模型。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select ranger_mini_v3_upper_description
source install/setup.bash
ros2 launch ranger_mini_v3_upper_description display.launch.py
```

如果要在无显示器的工控机上发布模型，给启动命令加上 `rviz:=false`。display.launch.py 使用 Xacro。普通 URDF 是 prepare_scene --urdf 生成的仿真快照，另含 IMU 外参、轮胎碰撞体和转向控制增益修正。URDF 通过 `package://` 引用本包的网格，使用时需加载工作空间。

## 装配基准

- 保留官方底盘的四个转向关节和四个轮转关节。上装通过固定关节 `upper_assembly_mount` 连到 `base_link`。
- STEP 以毫米为单位。转网格时将 CAD 的 +Y、−X、+Z 分别映射到 ROS 的前、左、上。上装方向根据 CAD 几何判断，前后对应关系需用实物确认。
- 以装配件安装孔组的中心和 STEP 的 Z=0 面为基准。模型将该面放在距 `base_link` 0.025 m 的官方底盘碰撞顶面，离地约 0.345 m。安装紧固件略低于该面。装配前请核对实车孔位、板厚和安装偏移。
- `mount_x`、`mount_y`、`mount_z` 使用米，`mount_roll`、`mount_pitch`、`mount_yaw` 使用弧度。上装包络约 790 × 512 × 390 mm。
- 上装碰撞由 4 个包络盒近似。上装质量设为 10 kg，质心与惯量按包络估算，仅用于模型加载与初步仿真。开展动力学或倾覆评估前，请替换为实测质量、质心和惯量。独立显示仅发布关节和模型，完整传感器仿真需通过 ranger_gazebo 启动。
- STEP 转为单个网格，统一用灰色显示。转换器跳过了 7 个无法三角化的面，外轮廓尺寸与 STEP 核对一致。

## 资产来源

底盘来自 [AgileX 官方仿真仓库](https://github.com/agilexrobotics/ugv_gazebo_sim/tree/49e93b4b936f33880f92102d9a1f0d8a8552efd5/ranger_mini/ranger_mini_v3)，基于其中的 `ranger_mini.xacro` 及配套 DAE 网格。保留底盘几何和关节，移除了原 ROS 1 Gazebo 控制插件及其传动标签。上装来自用户提供的 `上装.STEP`。

