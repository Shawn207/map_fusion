# map_fusion

**English** | [简体中文](README.zh-CN.md)

Fuse the point-cloud maps recorded separately by Spot and the UAV into one frame: extract the clouds from two ROS1 bags, correct the offset between the two maps with a rigid ICP, write the merged PCD, and open it in CloudCompare.

```bash
~/map_fusion/fuse_maps.py --spot spot.bag --uav flight.bag --out ~/bags/fused_xxxx
```

## What problem it solves

Each robot runs its own odometry and mapping, and the clouds are already placed in a shared world frame (`map`) through an initial static transform. That transform is inaccurate, and each map has its own mapping error, so the two maps do not line up when overlaid.

This tool estimates **one rigid transform** (6 DoF) that aligns the UAV map to the Spot map. It does not correct drift or deformation inside either map. On the 2026-12-05 data, the residual on overlapping planes after rigid alignment is about 2–3 cm, comparable to the surface thickness of each map on its own, so no pose-graph optimization or bundle adjustment is applied.

## Requirements

| Dependency | Notes |
|---|---|
| Python 3 + numpy + scipy | The versions shipped with Ubuntu 24.04 are enough |
| CloudCompare | Only for the final visualization; optional. Installation is described at the end |

No ROS installation is needed. Bags are parsed directly by `minibag.py`, so `fuse_maps.py` and `minibag.py` must stay in the same directory.

## Input

Two **ROS1** bags (`.bag`, format v2.0), each holding one robot's point cloud and odometry. Other topics in the bags are ignored.

| | Cloud topic (`sensor_msgs/PointCloud2`) | Odometry topic (`nav_msgs/Odometry`) |
|---|---|---|
| Spot | `/spot/cloud_registered_1hz` | `/spot/odom` |
| UAV | `/uav/cloud_registered_1hz` | `/uav/Odometry` |

Requirements on the clouds:

- They are per-scan clouds **already registered to the robot's own world frame** (for example FAST-LIO's `cloud_registered`), not raw scans in the sensor frame. The script stacks all scans to form the map.
- They have at least `x y z` fields. `intensity` is kept if present and filled with 0 otherwise.
- The Spot cloud's `frame_id` should be `map`. The UAV cloud is in its own odometry world frame (currently `uav/camera_init`).

## Options

| Option | Default | Description |
|---|---|---|
| `--spot` | required | Spot bag. Used as the reference; it is never moved |
| `--uav` | required | UAV bag. Gets aligned to the Spot map |
| `--out` | `./map_fusion_out/<timestamp>` | Output directory |
| `--spot-cloud` / `--spot-odom` | see table above | Spot topic names |
| `--uav-cloud` / `--uav-odom` | see table above | UAV topic names |
| `--map-frame` | `map` | Name of the world frame |
| `--uav-init X Y Z YAW_DEG` | none | Initial transform `map -> UAV cloud frame` given by hand; highest priority |
| `--voxel` | `0.05` | Voxel size (m) used for ICP and for the metrics |
| `--no-icp` | off | Apply only the initial transform, skip ICP |
| `--no-view` | off | Do not open CloudCompare |

## Pipeline

1. **Read the bags**: extract every cloud message and the odometry of both robots; drop points containing NaN.
2. **Initial transform**: bring the UAV cloud into the `map` frame. The transform is taken from, in order of priority:
   1. `--uav-init` on the command line;
   2. the `map -> <UAV cloud frame>` transform in `/tf_static` of either bag;
   3. the value hard-coded in the script, `DEFAULT_UAV_INIT = (0, -1.73, 0.125, 0°)`, which is the one from the 2026-12-05 flight. A WARNING is printed when it is used.
3. **ICP**: both maps are voxel-downsampled with `--voxel`, then a rigid point-to-plane ICP aligns UAV → Spot.
   - Only locally planar points of the Spot map are used as targets (PCA over 20 nearest neighbours).
   - The correspondence distance is tightened in three stages: 0.5 m → 0.25 m → 0.10 m.
   - Residuals are weighted with a Cauchy kernel to reduce the influence of non-overlapping regions and dynamic objects.
4. **Write results**: apply the transform to the full-resolution clouds, write them out, and compute the overlap metrics before and after alignment.
5. **Visualize**: start CloudCompare in the background on `merged_aligned.pcd`; the script then exits.

For the two bags from 2026-12-05 (Spot 3.6 M points, UAV 1.14 M points) the whole pipeline takes about 13 seconds.

## Output

| File | Content |
|---|---|
| `merged_aligned.pcd` | Spot + aligned UAV |
| `spot_map.pcd` | Spot map (reference, unchanged) |
| `uav_aligned.pcd` | UAV map, initial transform + ICP correction |
| `uav_before_icp.pcd` | UAV map with the initial transform only (for comparison) |
| `T_map_from_uav_cloud_frame.txt` | Final 4×4 transform: `p_map = T · p_uav_cloud_frame` |
| `T_icp_correction_in_map.txt` | The ICP correction alone, expressed in the `map` frame and applied after the initial transform |
| `spot_traj_tum.txt` | Spot trajectory, `map` frame |
| `uav_traj_aligned_tum.txt` | UAV trajectory with the final transform applied, `map` frame |
| `report.txt` | Full copy of the terminal output |

Formats:

- **PCD**: binary, full resolution (no downsampling), fields `x y z intensity label`. `label` is 0 for Spot and 1 for UAV.
- **Trajectories**: TUM format, one `timestamp x y z qx qy qz qw` per line.
- **Transforms**: 4×4 text matrices, readable with `numpy.loadtxt`.

The two robots have different `intensity` ranges (in this dataset 0–180 for the UAV and up to about 5500 for Spot), so do not colour the merged cloud by intensity.

## Reading the terminal output

```
UAV->Spot before ICP: median NN dist 0.365 m | within 5 cm: 13.1% | 10 cm: 23.8% | 30 cm: 46.5%
ICP correction (in map frame): t=(-0.123, -0.093, -0.265) m  |t|=0.307 m  yaw=5.13 deg  total rot=5.20 deg
UAV->Spot after  ICP: median NN dist 0.081 m | within 5 cm: 41.5% | 10 cm: 51.9% | 30 cm: 56.3%
```

- **What the metrics mean**: for every (downsampled) UAV point, find the nearest point in the Spot map; report the median distance and the share of points closer than 5 / 10 / 30 cm.
- **The 30 cm column approximates the overlap ratio**: the two robots do not see the same region. In this dataset the UAV sees up to 10 m height while Spot only reaches about 4.7 m, so about 44% of the UAV points have no counterpart in the Spot map, and the 5 cm share cannot go much above 50%.
- **Judge by the before/after comparison**: a clear rise of the 5 cm share, ending close to the 30 cm share, means the overlapping part is well aligned.

The script prints a WARNING, without aborting, in these cases:

| WARNING | Likely cause |
|---|---|
| ICP did not improve the overlap | The initial transform is too far off, or the maps barely overlap |
| Correction larger than 1 m or 15° | ICP may have converged to a wrong alignment |
| Overlap below 30% after alignment | The two robots saw very different regions |
| Built-in default initial transform used | No `/tf_static` in the bags; see below |

## Checking the result in CloudCompare

1. Select the cloud in the DB Tree on the left.
2. In the Properties panel set **Scalar Field → Active** to `label`. With the default colour scale, blue is Spot and red is UAV.
3. Check that the two colours form a single layer on walls and floor; look closely at corners far from the origin and at high structures.
4. To see the misalignment before ICP, open `spot_map.pcd` together with `uav_before_icp.pcd`.

If nearby surfaces match while distant ones show double layers, what remains is a rotation error or drift inside one of the maps; the latter is beyond what this tool can fix.

## Troubleshooting

**`ERROR: topic ... not found`**
The bag has no topic with the default name. The error lists every PointCloud2 and Odometry topic in that bag; select the right one with `--spot-cloud` and friends. Also check that `--spot` and `--uav` are not swapped.

**`ERROR: cannot read ... as a ROS1 bag`**
Only ROS1 `.bag` files are supported. ROS2 bags (`.db3` / `.mcap`) have to be converted first.

**WARNING about the built-in default initial transform**
Neither bag has `map -> UAV cloud frame` in `/tf_static`. The default is valid only for the take-off position of 2026-12-05. If the take-off position changed, pass `--uav-init X Y Z YAW_DEG` with the approximate pose of the UAV odometry origin in the `map` frame. ICP can correct an initial error of roughly a few tens of centimetres and up to about ten degrees.

**`ERROR: ICP lost overlap`**
The initial transform is too far off and ICP cannot find enough correspondences. Same remedy as above.

**CloudCompare does not open**
The script looks for `CloudCompare` on `PATH` and in `~/.local/bin`, and needs a graphical display (`DISPLAY` or `WAYLAND_DISPLAY`). When running over SSH, add `--no-view` and open the PCD on the local machine afterwards.

## Known limitations

- Rigid alignment only; drift inside a single map is not corrected.
- If both robots are in the scene at the same time, each cloud contains traces of the other robot. Dynamic objects are not removed.
- ICP is a local optimization and relies on a roughly correct initial transform. There is no global registration (relocalization).
- The UAV trajectory transform assumes that the odometry frame equals the cloud frame. If they differ, only the ICP correction is applied and a NOTE is printed.
- Odometry is currently used only to export trajectories; it does not take part in the alignment.
- The random sampling seed of the ICP is fixed, so the same input gives the same result.

## Appendix: installing CloudCompare

The CloudCompare packages in apt and snap are version 2.11 (2020), which is old. On this machine it was built from source (master, 2.14 series, requires Qt 6) and installed to `~/.local`.

```bash
sudo apt install qt6-base-dev qt6-svg-dev qt6-tools-dev qt6-tools-dev-tools libpcl-dev

git clone --recursive https://github.com/CloudCompare/CloudCompare.git ~/src/CloudCompare
cd ~/src/CloudCompare && mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=$HOME/.local \
         -DPLUGIN_STANDARD_QPCL=ON -DPLUGIN_GL_QEDL=ON
make -j$(nproc) && make install
```

`PLUGIN_STANDARD_QPCL` is required for reading and writing PCD files.

**A local patch is needed on Ubuntu 24.04.** The system PCL exports VTK link targets that depend on Qt5, which clashes with Qt6; cmake fails with `INTERFACE_QT_MAJOR_VERSION property of "Qt5::Core" does not agree`. The fix is to edit `plugins/core/Standard/qPCL/PclUtils/CMakeLists.txt` and replace the line `find_package( PCL 1.9 REQUIRED )` with:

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

The checkout in `~/src/CloudCompare` already carries this patch; keep it when updating the source.
