# Ground Robot Simulation V0.1 / V0.2 Step 3 测试报告

测试日期：2026-08-13（Asia/Shanghai）

测试环境：Docker `bunker-aubo:melodic`，Ubuntu 18.04.6 / ROS Melodic / Gazebo 9.0.0 / MoveIt 1.0.11

宿主保护：未安装、升级或删除宿主 ROS Noetic/P450 软件包；代码和编译产物均在 `/home/lu/bunker_aubo_ws`。

## 验收结果

| 项目 | 结果 | 验证内容 |
|---|---|---|
| `catkin_make` | PASS | vendor overlay 与 5 个自有包编译完成，无 fatal/missing/undefined symbol |
| URDF / TF | PASS | `check_urdf`、单根树、唯一 parent、合法名称、D435 optical frame、transmission |
| BUNKER spawn | PASS | 模型有限值、静止、不漂移、不爆炸 |
| AUBO spawn | PASS | 6 关节存在；真实 FollowJointTrajectory 改变 Gazebo 关节位置 |
| AG95 spawn | PASS | 模型、关节限制、transmission、mimic plugin 正常 |
| D435 TF | PASS | `d435_mount_link`、`camera_link`、color/depth optical frame 连通且方向合规 |
| D435 RGB | PASS | `/camera/color/image_raw` 为 640×480 `rgb8`，实测约 15 Hz；CameraInfo 内参和 color optical frame 正确 |
| D435 Depth | PASS | `/camera/depth/image_rect_raw` 为 640×480 `32FC1` 米制深度，实测约 15 Hz；有效深度比例 35% |
| Brick in view | PASS | Gazebo 砖块中心投影 `(315,324)` 位于画面；像素深度 0.2853 m，与中心预测距离差 0.0266 m（半砖高度） |
| Eye-in-Hand follow | PASS | 肩关节 +0.1 rad 后相机平移 0.06654 m、图像持续更新；回观察姿态位置误差 0.00001 m |
| RGB-D runtime rostest | PASS | `test_rgbd_visibility_tf_and_eye_in_hand_motion`：1 test、0 failures、0 errors；检查真实消息、内参、TF、砖块深度匹配与随动 |
| RGB-D sync / mask | PASS | 4 路 ApproximateTime 同步，容差 0.04 s；实测输出 mask 约 64,019 pixels，debug RGB 轮廓与红砖一致 |
| Brick PointCloud | PASS | 实测 64,018–64,019 points/frame，深度 0.2816–0.3414 m；NaN/Inf/0/范围外深度已过滤 |
| Cloud geometry | PASS | 将点云 TF 转换到 world/brick local 后，100.00% 点落在砖块 box（15 mm 数值/渲染容差）内 |
| Perception isolation | PASS | 只发布 mask/debug RGB/PointCloud2；没有 `/brick_pose`，没有启动抓取节点 |
| 4DoF TF / geometry | PASS | 点云按时间戳转换到 `aubo_i5_base_link`；顶面 PCA/OBB、已知尺寸中心补偿和模 π yaw 正常 |
| 4DoF position error | PASS | 逐帧采样 Gazebo ground truth；30 帧 position mean/max = 0.811/1.519 mm；XY mean/max = 0.808/1.504 mm |
| 4DoF Z / yaw error | PASS | 30 帧 Z mean/max = 0.039/0.269 mm；yaw mean/max = 0.000426/0.001841 rad（0.0244°/0.1055°） |
| Pose isolation | PASS | 只发布 `/brick_pose_estimator/pose_debug` 和 MarkerArray；没有正式 `/brick_pose`，没有接入抓取 |
| Brick spawn | PASS | 尺寸/质量参数、box collision、重力与有限状态正常 |
| MoveIt Plan | PASS | OMPL 日志确认 `RRTConnect` 生成方案 |
| MoveIt Execute | PASS | `/arm_controller/follow_joint_trajectory` 执行，Gazebo 真关节跟随；非 fake controller |
| AG95 Open | PASS | action + 实测关节位置双重判定 |
| AG95 Close | PASS | 接触停滞后实测关节超过 0.20 rad；mimic 两侧同步 |
| Cartesian Approach | PASS | `computeCartesianPath` 完成比例 1.000，垂直下降 |
| Brick Pick | PASS | 受保护 attach 条件通过并建立 simulation-only fixed joint |
| Brick Lift | PASS | Cartesian 完成比例 1.000，Gazebo ground-truth 砖块 Z > 0.14 m |
| 连续完整抓取 | **PASS 5/5** | 每轮使用全新容器、ROS master 和 Gazebo 世界；状态机 SUCCESS 且实际砖块抬起 |

正式 5/5 日志保存在执行机 `/tmp/bunker_aubo_full_pick_retry_trial_1.log` 至 `_5.log`（临时文件，不纳入仓库）。可用 `scripts/run_acceptance.sh` 和 `scripts/run_full_pick_5x.sh` 重现。

## 已发现问题与修复

| 精确错误/现象 | 根因 | 修改 | 剩余影响 |
|---|---|---|---|
| Melodic `spawn_model: no such option: -static` | Melodic 脚本不支持该参数 | 在 BUNKER 测试模型的 Gazebo 属性中设 static | 无 |
| AUBO 启动后受重力坍落 | physics 在 controller 加载前已运行 | 参考 LARA 流程，暂停 spawn/加载 controller 后再 unpause | 已通过重复轨迹测试 |
| DH mimic plugin 编译失败（旧 Gazebo API） | 原嵌入插件与 Gazebo 9 API 不兼容 | 固定使用维护中的 roboticsgroup plugin SHA | 无 upstream 修改 |
| `libroboticsgroup_upatras...so` 找不到 | AG95 Xacro 使用历史库名 | vendor 构建后建立兼容 soname 符号链接 | 需先运行 vendor 构建脚本 |
| MoveIt 因 BUNKER 含 `.` 的 joint/link 名退出 | MoveIt 对非法资源名更严格 | 用结构化 XML 工具只清理 URDF name 字段，不改 mesh URI | 工具由 wrapper 调用 |
| MoveIt 报 incomplete robot state | 静止底盘的 16 个内部轮关节未受控 | V0.1 sanitizer 将这些关节设为 fixed | V0.3 导航前需重新设计底盘状态接口 |
| 初始状态 self-collision | AG95 厂商网格内部相邻/永不碰撞对 | 按 LARA/Scout 参考模型建立 SRDF collision matrix | 外部碰撞检查仍启用 |
| Gazebo spawn Z 与 TF 相差 0.36 m | 偏移只放在 spawn 参数，MoveIt 不知道 | 把偏移显式放入 `world → odom`，Gazebo 在 Z=0 spawn | 坐标现已一致 |
| 夹砖时 gripper trajectory ABORTED | 砖块阻止夹爪到达完全闭合目标 | action 失败后读取真实夹爪关节，超过闭合阈值才认定接触 | simulation-only 判据，实机需力/电流反馈 |
| 第一次 5 轮尝试第 3 轮 `AG95 open failed` | position controller 瞬时容差中止；旧逻辑未核对实际位置且不重试 | 打开动作加入实测目标容差验证与一次有界重试 | 修复后重新从 0 计数并通过 5/5 |
| attachment 首版拒绝，诊断 local=`[.005,.007,.224]` | 把腕部局部 Z（接近轴）误作横向轴 | 横向区域改为腕部局部 X/Y，同时保留总距离阈值 | 已在完整抓取中验证 |
| AUBO 在 BUNKER 上方悬空约 259 mm | 初始 `arm_mount_z=0.30` 误把 `base_link` 高度当成地面高度；实际安装区 BUNKER mesh 顶面在 `base_link` 下约 `z=0.0007` | 80 mm 安装座中心改为 `arm_mount_z=0.042`，底面 `z=0.002`，保留约 1.3 mm mesh 余量 | 降低 258 mm 后组合稳定测试通过，完整抓取重新 5/5 PASS；D435/AG95 末端外参不变 |
| headless 容器有相机 sensor 但无 ROS 图像 | Gazebo 9 camera sensor 仍需 OpenGL 渲染上下文，日志为 `Can't open display` / `Rendering is disabled` | 使用现有 NVIDIA Container Toolkit + X11 隔离启动方式；不改宿主 ROS/P450 | RGB-D 演示必须通过 `docker/run.sh` 或等价 X11/GPU 参数启动 |
| URDF 红色砖块在 Gazebo 中显示为白色 | Gazebo 9 未采用 URDF visual 内嵌 RGBA | 为 `brick_link` 显式设置 `Gazebo/Red` 材质，使简单颜色分割可重复 | 只改变砖块外观，不改变 collision/inertial/抓取参数 |
| 可见顶面长边一端被图像下边界截断，OBB 中心偏约 14 mm | 只对已看到的截断表面取边界中点，未利用已知砖长 | 检测顶面端点是否贴图像边界，以完整 0.240 m 长度从可靠端恢复中心 | 当前仿真误差降至约 0.8 mm；真实尺寸和边界阈值需标定 |

## 重现命令

```bash
cd /home/lu/bunker_aubo_ws
sg docker -c "docker run --rm -v /home/lu/bunker_aubo_ws:/ws -w /ws bunker-aubo:melodic bash -lc './scripts/build_workspace.sh && ./scripts/run_acceptance.sh'"
```

GUI 的 RViz Plan/Execute 入口已提供；自动测试 `moveit_execute.test` 在 headless 环境调用同一 move_group、planner 和真实 controller，验证结果不依赖画面观察。

RGB-D 因 Gazebo 9 OpenGL 要求使用独立 GPU/X11 验收，不加入 V0.1 headless 顺序脚本：

```bash
sg docker -c './docker/run.sh bash'
cd /ws
./scripts/run_rgbd_acceptance.sh
```

`rgbd_camera.test`、`perception_runtime.test` 与 `pose_estimation_runtime.test` 的最新结果均为 1 test、0 failures、0 errors；V0.1 默认关闭 RGB-D 后，`combined_robot.test` 与 `full_pick.test` 也分别为 1 test、0 failures、0 errors。
