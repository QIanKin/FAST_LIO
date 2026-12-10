# FAST-LIO2 · Rover X1 EDU

本目录用于 Livox MID-360 系列的雷达惯性里程计和增量点云建图。 [HKU-MARS FAST_LIO ROS 2 源码](https://github.com/hku-mars/FAST_LIO/tree/ROS2) · [FAST-LIO2 论文](https://arxiv.org/abs/2107.06829)

## 背包编译

越疆 Release 提供驱动和 `custom_msg/msg/LivoxPointcloud` 消息接口。在背包的主仓库目录执行编译。

```bash
cd /home/robot/navapex_dobot
git submodule update --init --recursive
source /opt/ros/humble/setup.bash
source /home/robot/robot_controller_release/ros2_packages/setup.bash
rosdep install --from-paths localization/FAST_LIO localization/fast_lio2_bridge --ignore-src --rosdistro humble -y
PYTHONNOUSERSITE=1 MAKEFLAGS=-j1 colcon build --base-paths localization/FAST_LIO localization/fast_lio2_bridge \
  --packages-select fast_lio fast_lio2_bridge --executor sequential --symlink-install \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DPYTHON_EXECUTABLE=/usr/bin/python3
source /home/robot/navapex_dobot/install/local_setup.bash
```

## 启动与接口

```bash
ros2 launch fast_lio2_bridge rover_mapping.launch.py
```

- 默认加载 [mid360.yaml](config/mid360.yaml)。Rover launch 自动启动越疆雷达驱动，并将 FAST-LIO 输入接到 `/livox_Lidar_node/xyz/pointcloud`（`custom_msg/msg/LivoxPointcloud`）和 `/livox_Lidar_node/imu/raw_data`（`sensor_msgs/msg/Imu`）。RViz 默认关闭，需要时加 `rviz:=true`。
- 主要输出是 `/Odometry`、`/cloud_registered` 和 `/Laser_map`，里程计 TF 为 `camera_init → body`。
- 建图时每处理 `pcd_save.accumulate_every_n_scans` 帧（默认 3）取一帧。复用 FAST-LIO 去畸变后的扫描，按 `pcd_save.voxel_size`（默认 0.10 m）降采样，剔除水平距离小于 `pcd_save.min_horizontal_range`（默认 0.50 m）的点，并缓存雷达坐标系点云和对应位姿。
- `/map_save` 使用独立回调执行后端。先在里程计半径内找历史关键帧，经 GICP 和双向重叠验证后做位姿图优化，再用优化后的雷达位姿做射线清理。输出二进制 PCD，Z 轴向上。`VIEWPOINT` 记录初始雷达位姿，实时 `/Laser_map` 在 `camera_init` 显示按实时里程计拼接的预览。
- `pcd_save.loop_closure` 和 `pcd_save.remove_dynamic` 默认开启，可在建图前关闭以对比结果。回环候选受 `loop_search_radius` 和 `loop_min_separation` 限制。动态清理要求不同扫描多次观测到同一体素为空，且空闲证据强于命中证据。一直被遮挡的区域可能保留动态点。
- `pcd_save.rear_crop_enabled` 默认关闭。开启时按后方扇区和高度裁剪导出扫描，默认在 `base_link` 系下使用 90° 扇区和 1.8 m 高度上限。裁剪需要与扫描时间对应的 `rear_crop_frame ← lidar_frame` TF，默认由驱动提供 `base_link ← livox_frame`。缺失时记录警告并保留该帧范围内的点。

地图默认保存到 `/home/robot/navapex_dobot/localization/map/map.pcd`。可用 `map_file_path:=/home/robot/navapex_dobot/localization/map/office.pcd` 指定文件。建图完成后，在关闭节点前调用保存服务。服务返回实际路径、点数、关键帧数、回环数和清理点数。同一路径上的 PCD 会被成功写出的快照替换。

```bash
ros2 service call /map_save std_srvs/srv/Trigger '{}'
```

背包随附的 MID-360S 驱动发布 `custom_msg/msg/LivoxPointcloud`，其话题也与默认值不同。接入时需确认输入消息、逐点时间戳和 IMU 数据单位。 [Rover X1 EDU 导航交接](../../docs/rover_x1_edu_navigation_handoff.md)

## 在保存的地图中定位

启动 Release 雷达驱动。把机器人停在建图起点附近，朝向尽量与建图启动时一致，等待 IMU 初始化和第一次点云对齐。

```bash
ros2 launch fast_lio2_bridge rover_localization.launch.py
ros2 launch fast_lio2_bridge rover_localization.launch.py map_file_path:=/home/robot/navapex_dobot/localization/map/office.pcd
```

默认读取 `/home/robot/navapex_dobot/localization/map/map.pcd`。启动位姿取自 PCD 的 `VIEWPOINT`。旧 PCD 若把 `VIEWPOINT` 留为默认值，就以地图原点和默认朝向为初值。启动时裁取起点附近的先验点云，由 GICP 验证对齐，再将先验地图装入固定 `ikd-Tree`。跟踪时由 FAST-LIO 的 IMU 预测和点到平面匹配更新位姿。定位模式只读 PCD。

- `/localization/pose` 为地图坐标下的 IMU `body` 位姿。FAST-LIO 发布 `/Odometry` 和 `camera_init → body` TF。定位 launch 添加固定的 `body → base_link`，MID-360 驱动发布 `base_link → livox_frame`。对齐后，可通过 `map → camera_init → body → base_link` 查询机器狗的完整 3D 位姿。
- `body → base_link` 由 `mid360.yaml` 中的 `body → livox_frame` 和驱动 `lidar_tf_config.json` 中的 `base_link → livox_frame` 合成。二维导航使用 `map`、`camera_init`、`base_link` 作为 global、odom、robot base frame。
- 当前地图初始化以 PCD 的 `VIEWPOINT` 为起点，仅在建图起点附近、朝向相近时有合理初值。它还不支持地图任意位置的未知初值全局重定位。
- `/Laser_map` 显示加载的地图。`/localization/status` 显示等待初始对齐、初始对齐失败、已对齐、跟踪或跟踪丢失。跟踪丢失时暂停发布定位位姿，匹配质量恢复后再发布。
- 输入是带逐点时间的雷达点云和配套 IMU。默认起点附近的初始化是局部搜索，初始对齐持续失败时应核对地图文件、起点和朝向。

先验图初始化参考 EDU 的 GICP 定位，持续跟踪参考 FAST-LIO2 固定地图匹配。 [EDU 配准实现](../../tmp/dobot_edu_2dnav/src/localizer/src/localizers/icp_localizer.cpp) · [固定地图 FAST-LIO2](https://github.com/QuintinUmi/fastlio_localization) · [FAST-LIO2 初始对齐参考](https://github.com/PolarisXQ/Fast-LIO2-Localization)

## 上游致谢

ROS 2 移植由 Ericsii 维护。FAST-LIO 上游贡献者包括 Wei Xu、Yixi Cai、Dongjiao He、Fangcheng Zhu、Jiarong Lin、Zheng Liu 和 Borong Yuan。上游致谢涵盖 LOAM、Livox Mapping、LINS 和 Loam Livox。 [Ericsii](https://github.com/Ericsii)

后端参考 FASTLIO2_ROS2 的位置先验回环、Ceres 三维位姿图示例，以及 DUFOMap 和 Pose_Graph_Optimization 的自由空间射线清理。 [FASTLIO2_ROS2](https://github.com/liangheming/FASTLIO2_ROS2) · [Ceres 位姿图示例](https://ceres-solver.googlesource.com/ceres-solver/+/master/examples/slam/pose_graph_3d/) · [DUFOMap](https://kth-rpl.github.io/dufomap/) · [Pose_Graph_Optimization](https://github.com/Kimkyuwon/Pose_Graph_Optimization/blob/main/src/saveMapData.cpp#L510)
