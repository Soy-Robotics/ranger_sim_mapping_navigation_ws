# bag_to_gazebo

将实车录制的 **Ouster 彩色点云和 IMU** 离线转换成带纹理、碰撞体和初始视角的 Gazebo Fortress 室内世界。输入只需一个 ROS 2 bag，无需已有地图、外部轨迹或手工墙线。处理期间不向 ROS 网络回放消息，不连接底盘。

## 1. 安装与加载

已按仓库首页编译整个工作空间的用户，可直接在工作空间根目录运行 `source install/setup.bash`，然后进入第 2 步。更新旧工作空间后需要重新编译。

**只用这个包**时，可以在新的 Bash 终端中按下面的方法下载。测试环境为 Ubuntu 22.04、ROS 2 Humble 和 Gazebo Fortress。ROS 2 环境需包含 rosbag2，预览需要 `ign gazebo` 和 OGRE，SDF 校验需要 `ign sdf`。

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install -y git build-essential cmake python3-colcon-common-extensions \
  python3-rosdep ros-humble-rosbag2
git clone --depth 1 --filter=blob:none --sparse \
  https://github.com/Soy-Robotics/soy_navkit_sim.git ~/bag_to_gazebo_ws
cd ~/bag_to_gazebo_ws
git sparse-checkout set src/bag_to_gazebo
```

如果已有完整仓库，或已把独立源码放在 `<工作空间>/src/bag_to_gazebo/`，跳过下载，在工作空间根目录执行以下命令。

```bash
source /opt/ros/humble/setup.bash
test -f /etc/ros/rosdep/sources.list.d/20-default.list || sudo rosdep init
rosdep update
rosdep install --from-paths src/bag_to_gazebo --ignore-src --rosdistro humble -y
colcon build --base-paths src/bag_to_gazebo --packages-select bag_to_gazebo \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/setup.bash
ros2 run bag_to_gazebo convert --help
```

每次新开终端，先进入所用的工作空间根目录，再执行 `source /opt/ros/humble/setup.bash` 和 `source install/setup.bash`。单包构建不依赖机器人模型、FAST-LIO 或 Nav2。

## 2. 选择 bag 并生成场景

把下方 `BAG` 改成自己的录制目录，先用 `ros2 bag info` 确认话题、消息类型和数量。点云字段及时间要求见[支持的录制数据](#支持的录制数据)。

```bash
BAG="$HOME/bags/floor1"
ros2 bag info "$BAG"
ros2 run bag_to_gazebo convert "$BAG" --name floor1_auto --preview
```

- 在没有图形桌面的终端中省略 `--preview`，转换完成后可复制整份场景目录到另一台电脑查看。
- 上例输出到当前目录下的 `scenes/floor1_auto/`。用 `--output` 指定**父目录**，不要选在 bag 目录内。省略 `--name` 时自动从输入名称生成。显式命名可使用英文字母、数字、下划线和短横线，首字符不能为短横线，最多 96 个字符。
- 转换会保护同名目录，重复测试请更换场景名。原始 bag 只读。录制数据和转换成品需要自行提供或生成。

下面的例子适用于自定义话题和安装高度。请按实际录制参数调整，尤其是雷达转速和坐标方向。

```bash
ros2 run bag_to_gazebo convert "$BAG" --output scenes --name hall_custom \
  --points /lidar/points --imu /lidar/imu --frame forward --hz 10 --height 0.85
```

使用默认传感器配置时也可以通过 launch 调用。该入口支持 `bag`、`output`、`name` 和 `preview` 四项参数。

```bash
ros2 launch bag_to_gazebo convert.launch.py bag:="$BAG" output:=scenes name:=hall_launch preview:=false
```

## 3. 验证与预览

传入生成的**场景目录**。第一条命令检查资源并调用 `ign sdf -k`，第二条命令在图形桌面打开静态世界。均无需原始 bag。

```bash
ros2 run bag_to_gazebo preview scenes/floor1_auto --check
ros2 run bag_to_gazebo preview scenes/floor1_auto
```

预览在独立的 Ignition 分区中启动，初始暂停。直接调用 Gazebo 时，可手动将场景父目录加入资源路径。

```bash
export IGN_GAZEBO_RESOURCE_PATH="$PWD/scenes:${IGN_GAZEBO_RESOURCE_PATH:-}"
ign gazebo --render-engine ogre --gui-config scenes/floor1_auto/floor1_auto_gui.config \
  scenes/floor1_auto/floor1_auto.sdf
```

**先查看 `plan.png` 和 `report.json`**，注意 `world.warnings`、`world.connected` 和 `world.min_clearance_m`。最后一项为轨迹中心到障碍或地面边缘的距离，减去 `radius_m` 才是模型中的水平余量。请在 Gazebo 中复核门口、玻璃墙和转角。新世界没有预先配置机器人出生点、导航地图或巡航路线。

## 支持的录制数据

- 优先输入含 `metadata.yaml` 的未压缩 ROS 2 bag 目录。分卷录制请传目录。也可传元数据文件或单个 `.db3`、`.mcap` 文件。MCAP 需要对应存储插件，例如 `ros-humble-rosbag2-storage-mcap`，本次实测使用 SQLite3。
- 默认点云话题 `/ouster/points`，类型 `sensor_msgs/msg/PointCloud2`。须为按激光线和方位列组织的点云，至少 8 行、128 列。字段为 float32 的 `x/y/z`、uint32 的 `t`（相对本帧开始的纳秒数）、按位打包为 uint32 或 float32 的 `rgb` 或 `rgba`。低 24 位为 RRGGBB，全零视为缺色。仅有强度、原始 UDP 包或独立视频的录制需要先生成带颜色和逐点时间的点云。
- 默认 IMU 话题 `/ouster/imu`，类型 `sensor_msgs/msg/Imu`，使用与雷达同一时间基准的 `header.stamp` 和绕向上 Z 轴的 `angular_velocity.z`，单位 rad/s。点云时间戳对应扫描开始。IMU 至少覆盖 90% 扫描时间，避免超过 1 秒的数据空洞。
- 建议在同一平层平稳采集，保证地面及近水平墙面可见，回到重复经过的位置，尽量覆盖玻璃旁的立柱与门框。雷达接近水平安装。系统会排除时间跨度、列时间跳变或有效点数异常的扫描，详见报告。
- 同规格约 29 GB 的数据建议额外预留 10 GB 工作空间，原始 bag 保持只读。密度增加、录制时间加长或使用更大纹理图时需增加余量。请使用相互兼容的 NumPy、SciPy、OpenCV，优先使用 ROS 所在发行版的软件包。

## 常调参数

| 参数 | 默认值 | 作用 |
|---|---|---|
| `--points`、`--imu` | 上述话题 | 覆盖传感器话题 |
| `--frame` | `os_lidar` | 将 XY 旋转 180°。点云已为 X 向前、Y 向左时选 `forward` |
| `--hz` | 10 | 每秒扫描圈数，须与实际雷达一致 |
| `--height` | 0.70 | 雷达距地面的近似高度，单位米。地面拟合允许约 ±0.28 米偏差 |
| `--near`、`--far` | 0.88、25 | 保留的三维量程，单位米。近端过滤车体回波 |
| `--stride` | 3 | 每帧交错抽样步长，设 1 保留全部有效点，增加资源占用 |
| `--voxel` | 0.04 | 重复观测筛选的体素边长，单位米 |
| `--radius` | 0.48 | 以雷达轨迹为圆心的扫掠半径，单位米。参与几何提取和通行性检查 |
| `--atlas-size` | 4096 | 正方形纹理图边长，支持 512、1024、2048、4096、8192 |
| `--keep-work` | 关闭 | 保留 `.work_*` 下的原始抽样、位姿、体素与彩色样本，供调试 |
| `--preview` | 关闭 | 导出后打开 Gazebo |

## 处理过程与边界

1. 按记录顺序解码并检查逐点时间，估计陀螺仪静止偏置，拟合各帧地面法线和雷达高度。
2. 用陀螺仪偏航增量预测运动，将近水平回波与局部关键帧子图做点到线匹配。双向验证重访匹配后优化平面位姿图，按主要墙面方向旋转地图。坐标原点是首个雷达中心在地面上的投影，Z 向上。此处采用包内平层算法，未调用 FAST-LIO 或 FAST-LIVO2。
3. 在每圈起点、中点和终点之间按逐点时间插值补偿运动，取至少两帧观测到的体素用于结构提取。结合高度分布、平面连通域和圆拟合，生成地面、直墙、低障碍物、圆柱及有观测支持的顶面。
4. 将原始有效 RGB 样本投影到模型各面，按距离和观测权重融合。缺失区域使用邻域颜色或同类表面估计色。报告的 `texture.direct_coverage` 是有颜色观测支持的表面纹素比例，分母包括背面及未扫到的表面。
5. 独立导出视觉网格与物理碰撞体。按默认 1.35 米高度范围检查录制轨迹到障碍的最小水平距离及膨胀栅格的连通性。几何提取时会保护雷达经过的通道，可能滤掉局部真实窄障碍。此检查仅用于场景自检，无法验证独立导航误差或真实车辆通行安全。

此版本针对地面平整、墙体大致正交的单层建筑。斜墙、玻璃、镜面、人群、楼梯、坡道和未观测空间可能被简化或留空。检查 `plan.png` 和实际渲染后再用于导航。生成的静态世界不含车辆、传感器噪声、定位、导航或任务脚本。

## 输出内容

| 文件 | 含义 |
|---|---|
| `<name>.sdf`、`<name>_gui.config` | 碰撞模型、物理与传感器系统、初始视角 |
| `scene.obj`、`scene.mtl`、`texture.png` | 带 UV 的视觉网格、材质与实测色纹理 |
| `trajectory.csv` | 帧号、扫描中点时刻、雷达中心 XYZ（米）和偏航（弧度） |
| `layout.json` | 地面范围、盒体与圆柱尺寸和类别，单位米 |
| `plan.png` | 叠加轨迹与起点的平面核对图，不作为 Nav2 栅格地图 |
| `report.json` | 参数、帧筛选、配准、耗时、纹理覆盖、碰撞和轨迹检查结果 |

移动成品时请复制完整的场景目录并保持目录名不变。SDF 通过 `model://<name>/scene.obj` 引用资源。预览中遇到白模时检查父目录资源路径和 OBJ、MTL、PNG 是否同时存在。

## 自动测试与实测参考

测试会在临时目录生成一个小型 SQLite3 bag，从序列化传感器消息开始，验证读包、配准、几何提取、C++ 纹理投影和场景导出。无需下载实测 bag。全仓的 `scripts/build.sh` 默认关闭测试，测试前请在工作空间根目录为本包显式打开 `BUILD_TESTING`。

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths src/bag_to_gazebo --packages-select bag_to_gazebo \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/setup.bash
colcon test --base-paths src/bag_to_gazebo --packages-select bag_to_gazebo \
  --return-code-on-test-failure
colcon test-result --test-result-base build/bag_to_gazebo --verbose
```

在一层大厅和展廊的 OS1-128 Rev8 实测中，约 29 GB 的 SQLite3 录制包含 2,450 帧彩色点云和 627,711 条 IMU 消息。程序剔除 6 帧时间异常数据，约 6 分 8 秒生成了 331 个碰撞体和一张 4096 × 4096 纹理图。实测验证了 Gazebo 加载、六个相机视角和两处落球接触。该结果仅用于说明单次重建的规模，未测量导航精度。

## 常见问题

| 现象 | 排查方法 |
|---|---|
| 找不到包或可执行文件 | 在编译的工作空间内执行 `source install/setup.bash`，用 `ros2 pkg prefix bag_to_gazebo` 核对加载路径 |
| 没有可用的 RGB 扫描 | 检查点云组织方式、颜色字段、逐点时间单位和 `--hz`。只有强度的点云无法直接生成实景纹理 |
| 报 IMU 时间不重合或配准丢失 | 核对传感器时钟和轴向，检查是否有长时间断流，必要时按连续时间段拆包 |
| 地面拟合失败 | 核对 `--height` 的单位和实际安装高度，确认雷达能扫到地面 |
| `sdf_checked=false` | 转换时没有找到 `ign`。安装 Gazebo Fortress 后再用 `preview … --check` 校验 |
| SciPy 提示 NumPy 版本超出范围 | 使用相互兼容的发行版软件包。若冲突来自用户目录，可试用 `PYTHONNOUSERSITE=1 ros2 run bag_to_gazebo convert --help` 所示的环境变量前缀运行转换 |
| 同名输出已存在 | 用 `preview` 打开旧场景，或为新任务指定未使用的 `--name` |
