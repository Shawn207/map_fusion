# map_fusion

[English](README.md) | **简体中文**

把 Spot 和 UAV 各自录制的点云地图融合到同一个坐标系：从两个 ROS1 bag 里提取点云，用刚体 ICP 修正两张地图之间的偏差，剔除两台机器人互相扫到对方的点，输出合并后的 PCD，并自动用 CloudCompare 打开。

```bash
~/map_fusion/fuse_maps.py --spot spot.bag --uav flight.bag --out ~/bags/fused_xxxx
```

## 它解决什么问题

两台机器人各自跑里程计和建图，点云已经按一个初始静态变换放进了同一个 world frame（`map`）。但静态变换不准，加上各自的建图误差，两张图叠在一起会错位。

本工具只估计**一个刚体变换**（6 自由度）把 UAV 地图对到 Spot 地图上。它不修正单张地图内部的漂移或形变。在 2026-12-05 的数据上，刚体对齐后重叠平面的残差约 2–3 cm，和单张地图自身的表面厚度相当，所以没有再做位姿图优化或 bundle adjustment。

## 依赖

| 依赖 | 说明 |
|---|---|
| Python 3 + numpy + scipy | Ubuntu 24.04 系统自带的版本即可 |
| CloudCompare | 只用于最后的可视化，可选；安装见文末 |

不需要安装 ROS。bag 由同目录下的 `minibag.py` 直接解析，所以 `fuse_maps.py` 和 `minibag.py` 必须放在一起。

## 输入

两个 **ROS1** bag（`.bag`，v2.0 格式），各包含一台机器人的点云和里程计。bag 里有其他 topic 不影响。

| | 点云 topic（`sensor_msgs/PointCloud2`） | 里程计 topic（`nav_msgs/Odometry`） |
|---|---|---|
| Spot | `/spot/cloud_registered_1hz` | `/spot/odom` |
| UAV | `/uav/cloud_registered_1hz` | `/uav/Odometry` |

对点云的要求：

- 是**已经配准到各自世界系**的逐帧点云（例如 FAST-LIO 的 `cloud_registered`），不是传感器系下的原始 scan。脚本直接把所有帧叠在一起当作地图。
- 至少有 `x y z` 字段；有 `intensity` 会一并保留，没有则填 0。
- Spot 点云的 `frame_id` 应为 `map`；UAV 点云在它自己的里程计世界系（目前是 `uav/camera_init`）。

## 参数

| 参数 | 默认值 | 说明 |
|---|---|---|
| `--spot` | 必填 | Spot 的 bag。作为基准，不会被移动 |
| `--uav` | 必填 | UAV 的 bag。会被对齐到 Spot 地图 |
| `--out` | `./map_fusion_out/<时间戳>` | 输出目录 |
| `--spot-cloud` / `--spot-odom` | 见上表 | Spot 的 topic 名 |
| `--uav-cloud` / `--uav-odom` | 见上表 | UAV 的 topic 名 |
| `--map-frame` | `map` | 世界系的 frame 名 |
| `--uav-init X Y Z YAW_DEG` | 无 | 手动给定初始变换 `map -> UAV 点云系`，优先级最高 |
| `--voxel` | `0.05` | ICP 和指标计算用的体素大小（米） |
| `--no-icp` | 关 | 只套初始变换，不做 ICP |
| `--keep-robots` | 关 | 不剔除两台机器人互相扫到对方的点 |
| `--box-margin` | `0.5` | collision box 每一侧的膨胀量（米） |
| `--spot-box` / `--uav-box` | 取自机器人配置 | body 系下的 collision box `XMIN YMIN ZMIN XMAX YMAX ZMAX`，覆盖配置文件 |
| `--robot-configs DIR ...` | 代码镜像 | 查找 `collision_box` 的 `autonomous_robot` cfg 目录 |
| `--no-view` | 关 | 不打开 CloudCompare |

## 处理流程

1. **读 bag**：提取两台机器人的全部点云帧和里程计，丢掉含 NaN 的点。
2. **初始变换**：把 UAV 点云转到 `map` 系。变换的来源按以下优先级：
   1. 命令行的 `--uav-init`；
   2. 任意一个 bag 的 `/tf_static` 里 `map -> <UAV 点云 frame>` 的变换；
   3. 脚本里写死的默认值 `DEFAULT_UAV_INIT = (0, -1.73, 0.125, 0°)`，即 2026-12-05 那次飞行的值。用到它时会打印 WARNING。
3. **ICP**：两张地图各自按 `--voxel` 体素降采样，然后做 UAV → Spot 的刚体 point-to-plane ICP。
   - 目标点只用 Spot 地图里局部平面性好的点（20 近邻 PCA）。
   - 对应距离阈值分三级收紧：0.5 m → 0.25 m → 0.10 m。
   - 残差用 Cauchy 核加权，降低非重叠区域和动态物体的影响。
4. **剔除对方机器人**：从每台机器人的点云里去掉扫到另一台机器人身上的点（详见下文）。
5. **写结果**：把变换作用到全分辨率点云上并输出。
6. **可视化**：后台启动 CloudCompare 打开 `merged_aligned.pcd`，脚本随即退出。

2026-12-05 的两个 bag（Spot 360 万点、UAV 114 万点）全流程约 13 秒。

## 剔除对方机器人

两台机器人同时在场时会互相扫到对方，在地图里沿对方的路径留下一串残影。第 4 步逐帧把它们去掉：

1. 对每一帧点云，取另一台机器人在该帧时间戳的位置（对其里程计做线性插值，在对齐后的 `map` 系下）。
2. 去掉这一帧里落在该位置周围一个盒子内的所有点。

**盒子的来源。** 起点是规划器使用的 `collision_box`，从 `autonomous_robot/cfg/<platform>/multi_robo_occ_map_param.yaml` 读取。优先读每台机器人自己的代码镜像，因为两个镜像里 UAV 的盒子不一致；找不到文件时用脚本里抄录的值。

| 机器人 | 配置文件（platform） | `collision_box`（body 系） | 实际使用的盒子（余量 0.5 m） |
|---|---|---|---|
| Spot | `~/spot_mirror/.../cfg/exploration_spot` | `[-0.3, -0.15, -0.15, 0.3, 0.15, 0.5]` | x/y 方向 ±0.80 m，z 从 −0.65 到 1.00 m |
| UAV | `~/uav_mirror/.../cfg/exploration_px4_uav` | `[-0.12, -0.12, 0.0, 0.2, 0.2, 0.2]` | x/y 方向 ±0.70 m，z 从 −0.50 到 0.70 m |

盒子从两方面取保守：

- **与朝向无关**：水平半边长取 collision box 中 `|x|`、`|y|` 的最大值，作为与地图坐标轴对齐的正方形。这和规划器里机器人间碰撞检查的构造方式相同，任何朝向下都成立。
- **膨胀**：每一侧再加 `--box-margin`（默认 0.5 m）。规划器自己的余量是 0.1 m，在这里不够：2026-12-05 的数据里，UAV 看到的 Spot 沿 Spot 的 x 轴分布在约 −0.8 到 +0.2 m，z 向下到约 −0.6 m（腿），明显超出规划器的盒子。这个余量同时吸收两台机器人之间的时钟偏差，以及本脚本所用位姿坐标系与规划器所用坐标系之间的偏移。

**超出对方 bag 时间范围的帧。** 两个 bag 的时间段通常不完全重合。对于在对方里程计开始之前或结束之后采集的帧，沿用对方的第一个或最后一个已知位姿，即假设它停在那里没动。2026-12-05 的数据里，388 帧 Spot 点云中有 203 帧属于这种情况（UAV 的 bag 已结束、UAV 落在地上），Spot 在那里仍然能扫到它。

**2026-12-05 数据上的结果**：UAV 点云去掉 4,252 个点（0.37%），Spot 点云去掉 26,823 个点（0.75%）。被去掉的点写在 `removed_robot_points.pcd` 里，方便检查。

需要了解的副作用：

- 盒子里的真实结构也会被一并去掉，主要是机器人脚下的那块地面。只有当对方不在那里时这块地面被扫到过，它才会保留在地图里。
- 剔除在 ICP 之后进行，所以 ICP 本身仍然会看到这些机器人残影。它们不到数据的 1%，并且会被鲁棒核降权。
- 机器人不会从自己的点云里剔除打在自己身上的点。

## 输出

| 文件 | 内容 |
|---|---|
| `merged_aligned.pcd` | Spot + 对齐后的 UAV |
| `spot_map.pcd` | Spot 地图（基准坐标系，未被移动） |
| `uav_aligned.pcd` | UAV 地图，初始变换 + ICP 修正 |
| `uav_before_icp.pcd` | UAV 地图，只套初始变换（对比用） |
| `removed_robot_points.pcd` | 作为“对方机器人”被剔除的点；`label` 表示它们来自哪台机器人的点云 |
| `T_map_from_uav_cloud_frame.txt` | 最终 4×4 变换：`p_map = T · p_uav点云系` |
| `T_icp_correction_in_map.txt` | 单独的 ICP 修正量，在 `map` 系下、作用于初始变换之后 |
| `spot_traj_tum.txt` | Spot 轨迹，`map` 系 |
| `uav_traj_aligned_tum.txt` | UAV 轨迹，已套用最终变换，`map` 系 |
| `report.txt` | 终端输出的完整记录 |

格式说明：

- **PCD**：binary，全分辨率（不降采样），字段为 `x y z intensity label`。`label` 为 0 表示 Spot，1 表示 UAV。除非加了 `--keep-robots`，所有地图 PCD 都已剔除对方机器人的点。
- **轨迹**：TUM 格式，每行 `timestamp x y z qx qy qz qw`。
- **变换矩阵**：4×4 文本，可用 `numpy.loadtxt` 读取。

两台机器人的 `intensity` 量程不同（本数据集里 UAV 为 0–180，Spot 最高约 5500），合并后不要按强度统一上色。

## 怎么读终端输出

```
UAV->Spot before ICP: median NN dist 0.365 m | within 5 cm: 13.1% | 10 cm: 23.8% | 30 cm: 46.5%
ICP correction (in map frame): t=(-0.123, -0.093, -0.265) m  |t|=0.307 m  yaw=5.13 deg  total rot=5.20 deg
UAV->Spot after  ICP: median NN dist 0.081 m | within 5 cm: 41.5% | 10 cm: 51.9% | 30 cm: 56.3%
```

- **指标的含义**：对每个（降采样后的）UAV 点，找 Spot 地图里最近的点，统计距离的中位数，以及距离小于 5 / 10 / 30 cm 的点所占比例。
- **30 cm 这一列近似是"重叠率"**：两台机器人看到的区域不完全相同。本数据集里 UAV 能看到 10 m 高处而 Spot 只到约 4.7 m，所以约 44% 的 UAV 点在 Spot 地图里本来就没有对应，5 cm 比例的上限也就在 50% 上下。
- **判断好坏看的是前后对比**：5 cm 比例明显上升、且接近 30 cm 比例，说明重叠部分已经贴合。

脚本在以下情况会打印 WARNING，但不会中止：

| WARNING | 可能的原因 |
|---|---|
| ICP 没有改善重叠 | 初始变换偏差太大，或两张图几乎没有重叠 |
| 修正量超过 1 m 或 15° | ICP 可能收敛到了错误的位置 |
| 对齐后重叠不足 30% | 两台机器人看到的区域差别太大 |
| 使用了内置默认初始变换 | bag 里没有 `/tf_static`，见下文 |

## 在 CloudCompare 里检查

1. 在左侧 DB Tree 选中点云。
2. 在 Properties 面板把 **Scalar Field → Active** 设为 `label`。默认色带下蓝色是 Spot，红色是 UAV。
3. 看墙面、地面处两种颜色是否贴成一层；重点检查离原点远的墙角和高处。
4. 想看对齐前的错位，可以同时打开 `spot_map.pcd` 和 `uav_before_icp.pcd`。
5. 想检查对方机器人的剔除效果，把 `removed_robot_points.pcd` 叠在 `merged_aligned.pcd` 上：被去掉的点应该沿着两台机器人的路径分布。

如果近处贴合而远处有重影，说明残余的是旋转误差或单张地图内部的漂移，后者超出了本工具的能力范围。

## 常见问题

**`ERROR: topic ... not found`**
bag 里没有默认名字的 topic。报错信息会列出该 bag 里所有的 PointCloud2 和 Odometry topic，用 `--spot-cloud` 等参数指定即可。也请确认 `--spot` 和 `--uav` 没有传反。

**`ERROR: cannot read ... as a ROS1 bag`**
只支持 ROS1 的 `.bag`。ROS2 的 bag（`.db3` / `.mcap`）需要先转换。

**使用了内置默认初始变换的 WARNING**
两个 bag 的 `/tf_static` 里都没有 `map -> UAV 点云系`。默认值只对 2026-12-05 那次的起飞位置成立。如果起飞位置变了，用 `--uav-init X Y Z YAW_DEG` 给出 UAV 里程计原点在 `map` 系下的大致位姿；ICP 能修正的初始误差大约在几十厘米、十度以内。

**`ERROR: ICP lost overlap`**
初始变换错得太远，ICP 找不到足够的对应点。处理方法同上。

**地图里还能看到机器人的残影**
调大 `--box-margin`，或用 `--spot-box` / `--uav-box` 给一个更大的盒子。同时留意输出里“多少帧沿用了首末位姿”那一行：如果对方在它的 bag 没有录制的时段里移动过，那些帧里它的位置是未知的。

**地面或附近物体被去掉太多**
调小 `--box-margin`（规划器用的是 0.1），或用 `--keep-robots` 关闭这一步。

**CloudCompare 没有自动打开**
脚本在 `PATH` 和 `~/.local/bin` 里找 `CloudCompare`，并且需要有图形显示（`DISPLAY` 或 `WAYLAND_DISPLAY`）。通过 SSH 运行时请加 `--no-view`，之后在本机手动打开 PCD。

## 已知限制

- 只做刚体对齐，不修正单张地图内部的漂移。
- 只剔除对方机器人，方法是在其记录的位姿周围取一个盒子。其他动态物体（例如人）不会被剔除。
- ICP 是局部优化，依赖初始变换大致正确，没有全局配准（重定位）能力。
- UAV 轨迹的变换假设里程计的 frame 和点云的 frame 相同；不同时只套用 ICP 修正量，并在输出里给出 NOTE。
- 里程计用于剔除对方机器人和导出轨迹，不参与对齐。
- ICP 的随机采样种子是固定的，同样的输入会得到同样的结果。

## 附：CloudCompare 的安装

apt 和 snap 里的 CloudCompare 是 2.11（2020 年），较旧。本机是从源码编译的 master（2.14 系列，需要 Qt 6），装在 `~/.local`。

```bash
sudo apt install qt6-base-dev qt6-svg-dev qt6-tools-dev qt6-tools-dev-tools libpcl-dev

git clone --recursive https://github.com/CloudCompare/CloudCompare.git ~/src/CloudCompare
cd ~/src/CloudCompare && mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=$HOME/.local \
         -DPLUGIN_STANDARD_QPCL=ON -DPLUGIN_GL_QEDL=ON
make -j$(nproc) && make install
```

`PLUGIN_STANDARD_QPCL` 是读写 PCD 必需的。

**Ubuntu 24.04 上需要一个本地补丁。** 系统的 PCL 会导出依赖 Qt5 的 VTK 链接目标，和 Qt6 冲突，cmake 会报 `INTERFACE_QT_MAJOR_VERSION property of "Qt5::Core" does not agree`。解决办法是修改 `plugins/core/Standard/qPCL/PclUtils/CMakeLists.txt`，把原来的 `find_package( PCL 1.9 REQUIRED )` 一行换成：

```cmake
find_package( PCL 1.9 REQUIRED COMPONENTS common io features filters keypoints search surface kdtree )
# local patch: system PCL exports VTK (Qt5) targets that clash with Qt6; qPCL does not use them
list( FILTER PCL_LIBRARIES EXCLUDE REGEX "^VTK::" )
foreach( _pcl_tgt ${PCL_LIBRARIES} pcl_2d pcl_geometry pcl_ml pcl_segmentation pcl_registration pcl_tracking pcl_recognition pcl_stereo )
	if( TARGET ${_pcl_tgt} AND _pcl_tgt MATCHES "^pcl_" )
		get_target_property( _pcl_ill ${_pcl_tgt} INTERFACE_LINK_LIBRARIES )
		if( _pcl_ill )
			list( FILTER _pcl_ill EXCLUDE REGEX "^VTK::" )
			set_target_properties( ${_pcl_tgt} PROPERTIES INTERFACE_LINK_LIBRARIES "${_pcl_ill}" )
		endif()
	endif()
endforeach()
```

`~/src/CloudCompare` 里已经打好了这个补丁；以后更新源码时注意保留。
