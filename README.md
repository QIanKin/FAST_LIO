# FAST-LIO2 · Rover X1 EDU

本目录用于 Livox MID-360 系列的雷达惯性里程计和增量点云建图。 [HKU-MARS FAST_LIO ROS 2 源码](https://github.com/hku-mars/FAST_LIO/tree/ROS2) · [FAST-LIO2 论文](https://arxiv.org/abs/2107.06829)

## 本地构建

在本目录执行。本包编译时使用 Livox 驱动提供的 `livox_ros_driver2/msg/CustomMsg`，需先构建该驱动的 ROS 2 Humble 工作区。 [Livox ROS Driver 2](https://github.com/Livox-SDK/livox_ros_driver2)

```bash
git submodule update --init -- include/ikd-Tree
source /opt/ros/humble/setup.bash
source ~/ws_livox/install/local_setup.bash
rosdep install --from-paths . --ignore-src -y
colcon build --paths . --packages-select fast_lio --symlink-install \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/local_setup.bash
```

将 `~/ws_livox` 换成驱动工作区的实际路径。

## 启动与接口

```bash
ros2 launch fast_lio mapping.launch.py rviz:=false
```

- 默认加载 [mid360.yaml](config/mid360.yaml)，订阅 `/livox/lidar`（`livox_ros_driver2/msg/CustomMsg`）和 `/livox/imu`（`sensor_msgs/msg/Imu`）。使用 `rviz:=true` 可打开随包的 ROS 2 RViz 配置。
- 主要输出是 `/Odometry`、`/cloud_registered` 和 `/Laser_map`，里程计 TF 为 `camera_init → body`。
- 有建图数据时，用 `/map_save`（`std_srvs/srv/Trigger`）保存到 `map_file_path`。保存与地图发布分别由 `pcd_save.pcd_save_en` 和 `publish.map_en` 控制。

背包随附的 MID-360S 驱动发布 `custom_msg/msg/LivoxPointcloud`，其话题也与默认值不同。接入时需确认输入消息、逐点时间戳和 IMU 数据单位。 [Rover X1 EDU 导航交接](../../docs/rover_x1_edu_navigation_handoff.md)

## 上游致谢

ROS 2 移植由 Ericsii 维护。FAST-LIO 上游贡献者包括 Wei Xu、Yixi Cai、Dongjiao He、Fangcheng Zhu、Jiarong Lin、Zheng Liu 和 Borong Yuan。上游致谢涵盖 LOAM、Livox Mapping、LINS 和 Loam Livox。 [Ericsii](https://github.com/Ericsii)
