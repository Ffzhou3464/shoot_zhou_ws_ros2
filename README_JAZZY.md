# ROS 2 Jazzy 虚拟机运行

本目录增加了独立的 `ros2_ws` overlay，使用原仓库的 Abot URDF、网格和 `shoot` 地图。原有 ROS 1/Catkin 源码和启动脚本没有迁移或改写。

## 构建

在仓库根目录执行：

```bash
source /opt/ros/jazzy/setup.bash
colcon build \
  --base-paths ros2_ws/src \
  --build-base ros2_ws/build \
  --install-base ros2_ws/install
source ros2_ws/install/setup.bash
```

## 启动仿真

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 launch shoot_bringup sim.launch.py headless:=true
```

默认 `scan_source:=map render_engine:=ogre` 适用于当前 VM：Gazebo 按原地图生成静态场景，`/static_map_scan` 使用同一占据栅格和 `/odom` 做 360 束射线计算并发布 `/scan`。这是仿真数据，场景只有静态地图，没有雷达噪声或动态障碍物；它不代表实体雷达读数。

若在 GPU 渲染正常的主机上使用 Gazebo GPU 雷达：

```bash
ros2 launch shoot_bringup sim.launch.py \
  scan_source:=gazebo render_engine:=ogre2 headless:=true
```

`headless:=false` 可打开 Gazebo 图形界面。当前 VM 的 Ogre2 传感器输出异常，因此默认使用 Ogre 1 和地图射线模式。

## 启动 Nav2

```bash
ros2 launch shoot_bringup nav.launch.py headless:=true rviz:=false
```

需要 RViz 时使用 `rviz:=true`。默认导航模式与仿真模式使用相同的地图射线扫描。Nav2 footprint 按仿真 SDF 中的底盘和车轮外形设置。

## 主要话题

- `/cmd_vel`：底盘速度命令
- `/odom`、`/tf`：仿真里程计和坐标变换
- `/scan`：地图射线仿真，或可选的 Gazebo GPU 雷达
- `/camera/image_raw`、`/camera/camera_info`：320×240 仿真相机，10 Hz
- `/shoot`、`/shoot_sim/request_count`：仿真射击请求及计数

仿真射击节点只记录请求，不打开串口，也不模拟命中结果。原仓库的实体设备启动脚本仍属于 ROS 1 硬件路径。
