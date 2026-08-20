# BUNKER + AUBO i5 + AG95 + D435 仿真 V0.1 / V0.2 Step 3

本工作空间实现一个可复现的 ROS 1 移动机械臂抓砖基线：标准 AgileX BUNKER 固定底盘、AUBO i5、DH AG95、末端 Eye-in-Hand D435 外观/TF 和规则砖块。输入仅为标准 `/brick_pose`，执行几何俯视抓取、MoveIt RRTConnect 预抓取、笛卡尔下降、夹爪闭合、受保护仿真附着和笛卡尔抬升。

V0.1 抓取基线保持不变；Ground-only V0.2 视觉抓取闭环也保持独立。新增的 BUNKER 导航 Demo 仅接收人工 Approach Pose，使用 ROS navigation 的 `move_base`、Navfn 和 DWA local planner 驱动 Gazebo 底盘；它不自动生成目标，也不触发机械臂抓取。

## 隔离环境

- 宿主机：Ubuntu 20.04 / ROS Noetic / P450（未修改其 ROS 包和配置）
- 容器：Ubuntu 18.04.6、ROS Melodic、Gazebo 9.0.0、MoveIt 1.0.11、catkin、ros_control
- Docker 镜像：`bunker-aubo:melodic`
- GUI：NVIDIA Container Toolkit，容器使用 `--gpus all`；旧版 Qt 以 `DBUS_FATAL_WARNINGS=0` 避免将非致命 D-Bus 清理警告升级为进程中止
- 工作空间：`/home/lu/bunker_aubo_ws`（容器内挂载为 `/ws`）

Docker 组权限需要重新登录后永久生效；当前终端也可在命令外层使用 `sg docker -c '...'`。所有构建和运行命令均在容器中执行，不 source 宿主机 Noetic。

## 工作空间结构

```text
bunker_aubo_ws/
├── docker/                         # Melodic 镜像和 GUI 容器入口
├── scripts/                        # vendor 构建、工程构建、验收脚本
├── src/
│   ├── third_party/                # 原样、固定提交的上游源码
│   └── bunker_aubo_project/
│       ├── bunker_aubo_description
│       ├── bunker_aubo_gazebo
│       ├── bunker_aubo_moveit_config
│       ├── brick_rgbd_perception
│       ├── brick_pick_demo
│       └── bunker_navigation
├── upstream.repos                  # 可复现的上游 URL + SHA
├── README.md
└── TEST_REPORT.md
```

`vendor_ws` 只编译实际复用的四个上游包；根工作空间只编译四个自有包。这避免把多个历史工作空间中同名 AUBO/MoveIt 包混到一起。`src/third_party` 没有项目补丁。

## 固定的上游版本

| 仓库 | 参考分支 | 固定提交 | 用途 |
|---|---|---|---|
| `agilexrobotics/bunker_ros` | master | `6ae0a1da92a0` | 官方 BUNKER ROS 参考 |
| `agilexrobotics/ugv_gazebo_sim` | master | `27633a956c84` | 标准 BUNKER description/Gazebo 模型 |
| `agilexrobotics/scout_cobot_sim` | master | `e795e67a2a1a` | 移动底盘 + 机械臂组织方式及 AG95 模型 |
| `AuboRobot/aubo_ros_driver` | main | `295007ea64ed` | AUBO 官方结构参考 |
| `AuboRobot/aubo_ros_driver/aubo_description` | submodule | `47fa5e02fa87` | 官方 description 子模块参考 |
| `ian-chuang/aubo_robot` | melodic | `14f5b9b088be` | Melodic AUBO i5 description（实际编译复用） |
| `ian-chuang/LARA_AUBOi5_AG95` | main | `0403d14e7f9c` | AUBO i5 + AG95 Gazebo/MoveIt 集成参考 |
| `DH-Robotics/dh_gripper_ros` | master | `f59f9c2f4bc8` | DH 官方夹爪接口与模型参考 |
| `roboticsgroup/roboticsgroup_gazebo_plugins` | master | `509a32ea6acc` | Gazebo 9 兼容的 mimic joint 插件 |

精确来源以 `upstream.repos` 为准。部分上游根目录没有明确 LICENSE 文件；再发布前应逐包核对其 `package.xml` 和原仓库授权。项目自有包标注 BSD-3-Clause。

## 获取、构建和验收

已有工作空间可直接构建：

```bash
cd /home/lu/bunker_aubo_ws
sg docker -c './docker/build.sh'
sg docker -c "docker run --rm -v /home/lu/bunker_aubo_ws:/ws -w /ws bunker-aubo:melodic ./scripts/build_workspace.sh"
```

重新拉取固定上游时，在具备 `vcs` 的环境中运行：

```bash
mkdir -p src/third_party
vcs import --recursive src/third_party < upstream.repos
```

完整顺序验收（URDF、部件、真实 Gazebo controllers、MoveIt 执行、5 次完整抓取）：

```bash
sg docker -c "docker run --rm -v /home/lu/bunker_aubo_ws:/ws -w /ws bunker-aubo:melodic bash -lc './scripts/build_workspace.sh && ./scripts/run_acceptance.sh'"
```

## 启动 Demo

带 Gazebo GUI 的推荐方式是进入支持 X11 的容器，再启动一键 Demo：

```bash
cd /home/lu/bunker_aubo_ws
sg docker -c './docker/run.sh bash'
source /opt/ros/melodic/setup.bash
source /ws/vendor_ws/devel/setup.bash
source /ws/devel/setup.bash
roslaunch brick_pick_demo full_demo.launch gui:=true
```

`full_demo.launch` 默认发布一组可达的人工砖块位姿并自动执行抓取。无界面一键运行：

```bash
sg docker -c "docker run --rm -v /home/lu/bunker_aubo_ws:/ws -w /ws bunker-aubo:melodic bash -lc 'source /opt/ros/melodic/setup.bash; source /ws/vendor_ws/devel/setup.bash; source /ws/devel/setup.bash; roslaunch brick_pick_demo full_demo.launch gui:=false'"
```

也可分三个终端启动：

```bash
roslaunch bunker_aubo_gazebo brick_world.launch
roslaunch bunker_aubo_moveit_config moveit_planning_execution.launch start_gazebo:=false rviz:=true
roslaunch brick_pick_demo brick_pick.launch
```

上述命令均应在已 source `/ws/vendor_ws/devel/setup.bash` 和 `/ws/devel/setup.bash` 的 Melodic 容器终端执行。RViz 的 MotionPlanning 面板默认规划组为 `manipulator`；Plan/Execute 通过 `/arm_controller/follow_joint_trajectory` 驱动 Gazebo 真关节，不使用 fake controller。

## D435 RGB-D Demo（V0.2 Step 1）

D435 独立演示不会启动 `brick_pick_node`，也不会发布 `/brick_pose`：

```bash
cd /home/lu/bunker_aubo_ws
sg docker -c './docker/run.sh bash'
source /opt/ros/melodic/setup.bash
source /ws/vendor_ws/devel/setup.bash
source /ws/devel/setup.bash
roslaunch bunker_aubo_gazebo camera_demo.launch gui:=true image_view:=true
```

启动后 AUBO 通过真实 Gazebo trajectory controller 运动到相机观察姿态，Gazebo、RGB 和 Depth 窗口持续运行。实际输出为：

```text
/camera/color/image_raw          sensor_msgs/Image (rgb8, 640x480, 15 Hz)
/camera/color/camera_info        sensor_msgs/CameraInfo
/camera/depth/image_rect_raw     sensor_msgs/Image (32FC1, metres, 640x480, 15 Hz)
/camera/depth/camera_info        sensor_msgs/CameraInfo
/camera/depth/points             sensor_msgs/PointCloud2 (附加输出)
```

RGB 使用 `camera_color_optical_frame`，Depth 使用 `camera_depth_optical_frame`。话题前缀、分辨率和频率可在 launch 命令覆盖，例如：

```bash
roslaunch bunker_aubo_gazebo camera_demo.launch \
  camera_topic_prefix:=/camera camera_image_width:=640 \
  camera_image_height:=480 camera_update_rate:=15.0
```

Gazebo 9 的 camera/depth sensor 即使 `gui:=false` 也需要渲染上下文；请使用 `docker/run.sh` 的 NVIDIA/X11 参数，普通无 DISPLAY 容器不会产生图像。Depth 为米制浮点图，`rqt_image_view` 默认 0–10 m 色阶下近距离画面偏黑，可把最大深度调到约 1 m 查看细节。

为保护 V0.1，`combined_robot.launch` 和 `brick_world.launch` 默认设置 `camera_enable_rgbd:=false`；只有 `camera_demo.launch` 显式开启传感器。GPU/X11 运行时验收命令如下，它会检查消息、CameraInfo、TF、砖块入画，并小幅移动机械臂验证 Eye-in-Hand 随动后自动回位：

```bash
cd /home/lu/bunker_aubo_ws
sg docker -c './docker/run.sh bash'
cd /ws
./scripts/run_rgbd_acceptance.sh
```

普通 `scripts/run_acceptance.sh` 继续验收原 V0.1 headless 抓取路径，不会加载 RGB-D sensor。

## Brick RGB-D 点云 Demo（V0.2 Step 2）

本步骤通过默认 `0.04 s` 容差的 `ApproximateTimeSynchronizer` 同步 RGB、Depth 和两路 CameraInfo；在已验证像素对齐的图像上做可配置 HSV 红色分割，仅保留最大连通域，再用同一 `(u,v)` 的 `32FC1` 深度和 `CameraInfo.K` 反投影。节点只输出 mask、debug RGB 和相机光学坐标系点云，不计算位姿、不发布 `/brick_pose`、不启动抓取节点。

```bash
cd /home/lu/bunker_aubo_ws
sg docker -c './docker/run.sh bash'
source /opt/ros/melodic/setup.bash
source /ws/vendor_ws/devel/setup.bash
source /ws/devel/setup.bash
roslaunch brick_rgbd_perception perception_demo.launch gui:=true rviz:=true
```

实际输出：

```text
/brick_rgbd_perception/mask        sensor_msgs/Image (mono8)
/brick_rgbd_perception/debug_rgb   sensor_msgs/Image (rgb8)
/brick_rgbd_perception/points      sensor_msgs/PointCloud2 (XYZ float32)
```

点云 header 使用 `camera_depth_optical_frame`。话题、同步队列/容差、HSV、形态学、最小连通域、深度范围和像素步长均在 `brick_rgbd_perception/config/brick_rgbd.yaml` 参数化。实测 RViz 结果如下：左上为轮廓 debug RGB，左中为 binary mask，右侧红色点云仅覆盖砖块表面。

![Brick RGB-D RViz verification](docs/images/rviz_brick_perception.png)

对应 Gazebo 场景（砖块显式使用 Gazebo 红色材质，collision/inertial 不变）：

![Gazebo brick perception scene](docs/images/gazebo_brick_perception.png)

## Brick 4DoF 位姿 Demo（V0.2 Step 3）

估计节点按 PointCloud2 时间戳查询 TF，将点云从 `camera_depth_optical_frame` 变换到 `aubo_i5_base_link`。它筛选砖块顶面，在水平 XY 平面做 PCA 得到长轴；XY 中心由投影边界、已知长宽和图像边界截断检测恢复，Z 中心由顶面高度减去已知半砖高得到，因此不是可见表面点的简单均值。长轴 yaw 采用模 π 表示，`yaw` 与 `yaw + π` 等价。

```bash
cd /home/lu/bunker_aubo_ws
sg docker -c './docker/run.sh bash'
source /opt/ros/melodic/setup.bash
source /ws/vendor_ws/devel/setup.bash
source /ws/devel/setup.bash
roslaunch brick_rgbd_perception pose_demo.launch gui:=true rviz:=true
```

仅发布调试接口：

```text
/brick_pose_estimator/pose_debug  geometry_msgs/PoseStamped
/brick_pose_estimator/markers     visualization_msgs/MarkerArray
```

`pose_debug` 的 frame 为 `aubo_i5_base_link`。它不是正式 `/brick_pose`，本步骤不会启动或连接抓取。RViz 中红色为提取点云，半透明绿色盒中心为估计几何中心，绿色箭头为砖块长轴：

![Brick 4DoF RViz verification](docs/images/rviz_brick_pose.png)

## BUNKER 人工 Approach Pose 导航

导航是显式 opt-in 模式；普通 V0.1/V0.2 launch 的底盘仍固定。进入 Melodic 容器并 source 两个工作空间后运行：

```bash
roslaunch bunker_navigation navigation_demo.launch gui:=true rviz:=true
```

可在 RViz 使用 **2D Nav Goal**，或从终端输入 `(x, y, yaw_deg)`：

```bash
rosrun bunker_navigation send_approach_pose.py 0.9 0.35 25
```

接口为 `/move_base`、`/cmd_vel`、`/odom`，目标 frame 为 `odom`。当前场景是无障碍 Approach Pose 精确停车验证，代价地图不接入虚构传感器；暂不包含砖块到 Approach Pose 的生成，也不连接 `/brick_pose` 或抓取。完整 10 位姿隔离测试：

```bash
src/bunker_aubo_project/bunker_navigation/scripts/run_navigation_matrix.py
```

## 人工 Brick Pose 输入

抓取节点只订阅 `geometry_msgs/PoseStamped` 类型的 `/brick_pose`。默认世界中的砖块中心为 `(0.75, 0, 0.0265)`：

```bash
rostopic pub -1 /brick_pose geometry_msgs/PoseStamped \
"header: {frame_id: 'world'}
pose:
  position: {x: 0.75, y: 0.0, z: 0.0265}
  orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}"
```

输入必须是 `world` frame、平放砖块的中心位姿；V0.1 使用其中的 yaw，不支持任意 roll/pitch。`manual_brick_pose_publisher.py` 只是测试输入源，未来视觉模块可以直接替换它而无需修改 `brick_pick_node`。

## Ground-only V0.2 自动视觉抓取

`brick_visual_pick` 是感知与 V0.1 抓取之间的独立质量门控层。机械臂到达 D435 观察姿态后，门控只接收 `brick_pose_estimator/pose_debug` 的新数据；连续 6 个唯一时间戳、至少 0.30 s、frame 正确且位置/yaw 稳定后，才一次性发布 latched `/brick_pose`。正式 pose 使用 `aubo_i5_base_link`，对应 launch 只覆盖 V0.1 的 planning frame；V0.1 默认 `world` 与几何抓取代码均未改变。

启动单个闭环（需要 GPU/X11 渲染）：

```bash
cd /home/lu/bunker_aubo_ws
sg docker -c './docker/run.sh bash'
source /opt/ros/melodic/setup.bash
source /ws/vendor_ws/devel/setup.bash
source /ws/devel/setup.bash
roslaunch brick_visual_pick visual_pick_demo.launch gui:=true rviz:=false
```

状态接口为 `/visual_pick/status`。通过时为 `POSE_PUBLISHED`；超时、错误 frame 或多帧不稳定时为 `PERCEPTION_REJECTED:<reason>`，不会发布 `/brick_pose`，因此 V0.1 不会启动抓取。

运行 20 个有效位姿和 1 个视野外拒绝对照：

```bash
cd /home/lu/bunker_aubo_ws
./scripts/run_visual_pick_matrix.py
```

每组均使用全新的 Gazebo/MoveIt/抓取进程。结果同时检查正式 pose、V0.1 阶段日志、成功参数及 Gazebo 砖块物理提升高度，输出到 `docs/results/visual_pick_e2e/<run_id>/`。

## 机器人和软件架构

```text
/brick_pose (人工；V0.2 可替换为 D435 感知)
        │
        ▼
brick_pick_node ── RRTConnect/Cartesian ──► move_group
        │                                      │
        ├── FollowJointTrajectory ─────────────┴──► arm_controller ─► AUBO Gazebo joints
        ├── FollowJointTrajectory ─────────────────► gripper_controller ─► AG95 + mimic joints
        └── /simulation/brick_attachment ──────────► guarded Gazebo plugin ─► temporary fixed joint
```

核心 TF 主链：

```text
world → odom → base_link → aubo_mount_link → aubo_i5_base_link
      → shoulder_link → upper_arm_link → forearm_link
      → wrist_1_link → wrist_2_link → wrist_3_link → ee_link
      ├→ ag95_base_link → AG95 fingers
      ├→ gripper_tcp_link
      └→ d435_mount_link → camera_link
                           ├→ camera_color_optical_frame
                           └→ camera_depth_optical_frame
```

`world → odom` 的 Z 偏移为 0.36 m，对应上游 BUNKER `base_link` 到履带接触面的高度。V0.1 底盘完全静止，16 个轮/履带内部关节在组合 URDF 中结构化转换为 fixed，MoveIt 不规划底盘。

## 参数

机械臂和相机安装初值集中记录在 `bunker_aubo_description/config/robot_mount.yaml`，对应 Xacro 参数：

```yaml
arm_mount:    {x: 0.15, y: 0.0, z: 0.042, roll: 0.0, pitch: 0.0, yaw: 0.0}
camera_mount: {x: 0.055, y: 0.0, z: 0.075, roll: 0.0, pitch: 0.0, yaw: 0.0}
```

其中 `arm_mount.z=0.042 m` 是 80 mm 安装座的中心高度，安装座底面在 `base_link` 下 `z=0.002 m`，与官方 BUNKER mesh 前部顶板贴合。真实尺寸确认后只需调整这些 Xacro 参数/launch 传参。D435 optical frame 使用 ROS 光学坐标约定；V0.2 Step 1 在不改变安装外参的前提下增加了 Gazebo RGB 与 Depth sensor/plugin。

砖块参数可由 `brick_world.launch` 参数覆盖，默认 `0.240 × 0.115 × 0.053 m`、`2.5 kg`，包含 box visual/collision、惯量、摩擦和重力。抓取参数集中在 `brick_pick_demo/config/grasp.yaml`：预抓取高度 0.15 m、抬升 0.15 m、Cartesian eef step 0.005 m、最低完成比例 0.95，默认夹砖窄边。

## 抓取状态机与控制

```text
WAIT_FOR_BRICK_POSE → OPEN_GRIPPER → GENERATE_GRASP
→ PLAN_PREGRASP → MOVE_PREGRASP → CARTESIAN_APPROACH
→ CLOSE_GRIPPER → VERIFY_GRASP → LIFT → SUCCESS / ERROR
```

- 机械臂：`position_controllers/JointTrajectoryController`，6 个 AUBO 关节。
- 夹爪：同类 controller 驱动 `left_outer_knuckle_joint`，Gazebo mimic 插件同步其余关节。
- 大范围预抓取：OMPL `RRTConnectkConfigDefault`。
- 接近和抬升：`computeCartesianPath`，世界 Z 方向直线运动。
- 打开：action 成功，或 action 容差中止但实测关节已进入 0.10 rad 打开容差；否则重试一次。
- 闭合：砖块接触可能使完整闭合轨迹中止，实测夹爪关节超过 0.20 rad 才接受为接触夹持。

## 仿真附着说明

This attachment mechanism is simulation-only. Real robot grasping does not use this mechanism.

`guarded_brick_attachment` 只在以下条件同时成立时建立 `wrist_3_link → brick_link` 临时 fixed joint：夹爪关节超过闭合阈值、砖块总距离小于 0.35 m、砖块处于末端局部横向 ±0.18 m 抓取区域。服务为 `/simulation/brick_attachment`，请求 `false` 可解除。该机制用于避免 Gazebo 9 接触/摩擦造成的随机滑落，不代表真实抓取验证。

## 已知限制

- 标准 BUNKER（非已确认的 BUNKER PRO）且 V0.1 固定不动；替换底盘时保留 `upper_body.xacro` 即可。
- AUBO 与 D435 外参是参考布局初值，必须用真实测量更新。
- D435 已有 RGB、Depth、CameraInfo；简单 HSV 分割和 4DoF 调试位姿已完成，但尚未通过正式 `/brick_pose` 接入抓取，当前抓取输入仍是人工发布。
- 当前颜色阈值针对 Gazebo 红色砖块；真实环境光照、相机噪声和相似颜色干扰需要更稳健的视觉模型。
- 当前 4DoF 估计假定砖块水平放置且尺寸已知；输入少于 60,000 点时抑制瞬态估计，此阈值需随真实相机分辨率、距离和遮挡重新标定。
- 砖块只支持平放和 yaw；没有任意 6 DoF 抓取。
- Gazebo 抓住后使用 simulation-only fixed joint；未模拟真实夹爪力、柔顺性和抓取质量。
- RViz GUI 需要宿主 X11；自动验收使用等价的 headless MoveIt Plan/Execute 测试。
- Gazebo 9 RGB-D 传感器需要 X11/OpenGL 渲染上下文；Depth 在 rqt 默认 0–10 m 色阶下显示较暗。
- OpenNI depth plugin 还发布 `/camera/depth/*_unused` 两个内部 RGB 辅助话题；后续接真实 RealSense 时只使用上文列出的规范接口。
- 上游 AG95 Xacro引用历史插件名，`setup_vendor_ws.sh` 为 Gazebo 9 兼容实现建立同类库的旧 soname 符号链接，没有修改 upstream。

## V0.2 后续感知

RGB-D 与 optical TF 已在 Step 1 完成，分割和相机系点集已在 Step 2 完成，机器人基坐标系 4DoF 调试位姿及 Gazebo 误差验证已在 Step 3 完成。后续保持现有抓取包不变：增加置信度、时序稳定和可达性检查，通过后才将结果转换为抓取要求的 frame 并发布正式 `/brick_pose`。V0.3 再把 BUNKER approach/navigation 作为独立模块接到精定位和抓取之前。
