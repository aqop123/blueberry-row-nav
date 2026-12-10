# 蓝莓果园单垄无图自主导航（ROS 2）

面向蓝莓果园垄间场景的自主导航工程。系统不依赖全局地图、激光 SLAM、Costmap 或外部里程计，仅使用单线 2D 激光雷达 `/scan` 和底盘三轴实际速度反馈 `/feedback_vel`，并严格遵守“同一时刻只允许 X / Y / Yaw 一个轴运动”的单轴分时互斥约束。

## 主要能力

- **激光雷达垄行感知**：外参变换、ROI 裁剪、左右垄边 RANSAC 拟合、EMA 平滑、置信度分级，以及前向/后向走廊、横向扫掠和旋转圆盘安全包络计算；垄边采用法向式直线表示，支持车体相对垄行接近 90° 的初始姿态。
- **目标预检**：校验 `/custom_goal` 坐标系与数值合法性，检查传感器时效、单次行程上限、前后走廊、横移扫掠矩形和旋转扫掠圆盘，危险目标直接拒绝执行。
- **临时局部坐标系 `temp_odom`**：目标在接收瞬间一次性锁存，运行期间用实际速度反馈积分位姿，并投影回当前 `base_link` 计算各轴剩余误差，避免旋转后坐标轴错乱。
- **单轴分时状态机**：按 `ALIGN_CENTERLINE(Z) → SHIFT_Y(Y) → MOVE_X(X) → FINAL_YAW(Z)` 分阶段执行；换轴需连续多帧反馈确认，任意时刻 `/cmd_vel` 只有一个轴非零。
- **安全看门狗**：扫描/速度断流、感知严重异常、换轴超时、电机堵转等情况下立即 `SAFETY_STOP` 并输出全零速度。
- **Gazebo 仿真验证**：一键启动蓝莓垄道/空世界、Clearpath do100 底盘、雷达桥接、导航节点与 RViz；内置 6 项自动化验收用例。

## 目录结构

```
.
├── design_docs/
│   ├── code_artifact.md        # 导航系统开发规格书
│   └── gazebo.md               # 仿真环境搭建与验收方案
├── src/
│   ├── blueberry_row_nav/              # 导航核心（感知/预检/里程计/控制/编排合为一个包）
│   │   ├── blueberry_row_nav/
│   │   │   ├── common/                 # 几何、参数、状态与数据模型
│   │   │   ├── perception/             # 垄行感知节点
│   │   │   ├── goal_check/             # 目标安全预检
│   │   │   ├── odom/                   # temp_odom 速度积分
│   │   │   ├── controller/             # 单轴分时状态机与看门狗
│   │   │   ├── navigation_node.py      # 编排节点
│   │   │   └── visualization_node.py   # 可视化节点
│   │   ├── config/                     # 参数
│   │   └── launch/                     # launch
│   ├── blueberry_sim_bringup/          # Gazebo 仿真集成与验收脚本
│   ├── laser_bridge/                   # 双雷达融合与点云桥接
│   └── virtual_maize_field/            # 农田场景生成器（ros2-ign 分支）
├── test_results/                       # 仿真验收结果 JSON
└── run_log/                            # 运行日志
```

## 环境依赖

- Ubuntu 22.04 + ROS 2 Humble（Python 3.10）
- `colcon`、`ament_flake8`、`ament_pep257`、`python3-pytest`
- Clearpath 仿真包：`ros-humble-clearpath-simulator`、`ros-humble-clearpath-config`、`ros-humble-clearpath-desktop`
- Gazebo / Ignition 桥接：`ros_gz_sim`、`ros_gz_bridge`、`ignition-gazebo6`
- `virtual_maize_field`（`ros2-ign` 分支，源码已包含在本工作空间 `src/` 下）

## 构建

```bash
source /opt/ros/humble/setup.bash
cd /path/to/blueberry_row_nav_spec_ws
colcon build --symlink-install
source install/setup.bash
```

## 运行导航节点

单独启动感知、导航编排和可视化节点：

```bash
ros2 launch blueberry_row_nav navigation.launch.py
```

该 launch 启动：

- `row_perception`：发布 `/row/observation`
- `row_navigation`：订阅 `/scan`、`/custom_goal`、`/feedback_vel`，发布 `/cmd_vel` 和 `/navigation/state`
- `row_navigation_viz`：发布 `/row/centerline`、`/row/left_boundary`、`/row/right_boundary` 等可视化 Marker

## 运行仿真

一键启动 Gazebo、do100 全向底盘、话题桥接、导航与 RViz：

```bash
ros2 launch blueberry_sim_bringup sim_row_nav.launch.py
```

常用参数：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `world_name` | `blueberry_rows.world` | `blueberry_sim_bringup/worlds/` 下的世界文件 |
| `headless` | `false` | 是否无界面启动 Gazebo |
| `rviz` | `true` | 是否启动 RViz |
| `spawn_x` / `spawn_y` / `spawn_yaw` | `0.0` / `-7.0` / `1.5708` | 机器人初始位姿 |
| `robot_config` | `clearpath_dingo_do100.yaml` | Clearpath 机器人配置 |
| `kill_stale` | `true` | 启动前清理残留 Gazebo 进程 |
| `optimize_world` / `optimize_robot` | `true` | 精简世界和机器人模型以加快仿真 |
| `static_plants` | `false` | 是否把植株设为静态；默认动态，机器人可推开植株 |

无植株空世界示例：

```bash
ros2 launch blueberry_sim_bringup sim_row_nav.launch.py \
  world_name:=empty_test.world headless:=true rviz:=false
```

> 仿真中默认使用 Ignition 原生 `VelocityControl` 插件驱动理想三轴运动，用于验证上层导航逻辑；不表示物理麦轮动力学已被精确仿真。

## 话题接口

| 话题 | 类型 | 方向 | 说明 |
| --- | --- | --- | --- |
| `/scan` | `sensor_msgs/msg/LaserScan` | 订阅 | 原始 2D 激光扫描 |
| `/feedback_vel` | `geometry_msgs/msg/Twist` | 订阅 | 底盘三轴实际速度反馈 |
| `/custom_goal` | `geometry_msgs/msg/PoseStamped` | 订阅 | 相对目标，`frame_id` 必须为 `base_link` |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 发布 | 严格单轴互斥速度指令 |
| `/row/observation` | `std_msgs/msg/String` | 发布 | 感知结果与诊断指标（JSON） |
| `/navigation/state` | `std_msgs/msg/String` | 发布 | 状态机阶段、状态码与停止原因（JSON） |
| `/row/centerline` 等 | `visualization_msgs/msg/Marker` | 发布 | 垄边与中心线可视化 |

`/custom_goal` 中的 `position.x/y` 和四元数偏航角表示**接收瞬间**相对于 `base_link` 的增量目标；节点会在预检通过后将其一次性锁存到 `temp_odom`，后续运动中不再重新解释。

## 主要参数

参数集中在：

- `src/blueberry_row_nav/config/params.yaml`
- `src/blueberry_sim_bringup/config/sim_nav_params.yaml`

关键参数包括：

- 感知：`row_width`、`roi_x_min/max`、`ransac_*`、`ema_alpha`、`conf_slow/stop_thresh`
- 车体包络：`robot_half_width`、`robot_half_length`、`front/rear/side_stop_dist`
- 控制与容差：`vx/vy/wz_max`、`kp_x/kp_y/kp_yaw`、`x/y/yaw_tol`
- 换轴与看门狗：`axis_switch_*`、`scan_timeout`、`vel_timeout`、`stall_timeout`

> RANSAC 相关参数目前为初始基准值，实车部署前仍需使用真实果园 `/scan` 数据包标定。

## 测试与验收

单元测试与代码风格检查：

```bash
colcon test
colcon test-result --verbose
```

仿真验收用例（需先启动仿真）：

```bash
ros2 run blueberry_sim_bringup sim_test_runner --case TC-01
ros2 run blueberry_sim_bringup sim_test_runner --case TC-02 \
  --goal-x 3.0 --goal-y 0.15 --goal-yaw 0.0
ros2 run blueberry_sim_bringup sim_test_runner --case TC-06 --fault simulate_stall

# 阶段 1 新增：默认垄道世界可直接执行
# 注意：每条用例都从全新仿真会话开始，避免上一条的目标/位姿影响下一条。
ros2 run blueberry_sim_bringup sim_test_runner --case TC-07 \
  --goal-y -0.30 --output test_results/TC-07.json
ros2 run blueberry_sim_bringup sim_test_runner --case TC-08 \
  --goal-yaw 1.57 --output test_results/TC-08.json
ros2 run blueberry_sim_bringup sim_test_runner --case TC-09 \
  --goal-x 1.0 --goal-y -0.10 --goal-yaw 0.5 --output test_results/TC-09.json
ros2 run blueberry_sim_bringup sim_test_runner --case TC-10 \
  --goal-x 16.0 --output test_results/TC-10.json
ros2 run blueberry_sim_bringup sim_test_runner --case TC-10 \
  --frame-id map --expect-reason INVALID_FRAME --output test_results/TC-10-invalid-frame.json
```

一键脚本（每条用例自动用独立仿真会话，结果写入 `test_results/`）：

```bash
./run_sim_acceptance.sh                       # 全套
./run_sim_acceptance.sh TC-04 TC-11 TC-13     # 指定用例
./run_fusion_diagnostics.sh                   # 外参偏置 + 运动抖动统计
./run_tc02_precision.sh                       # TC-02 距离-误差标定 + 重复性
```

用例说明：

- `TC-01`：零位移静止
- `TC-02`：组合位移与 `temp_odom` 闭环精度
- `TC-03`：非居中旋转防碰预检
- `TC-04`：横移全扫掠矩形防撞预检
- `TC-05`：单侧缺株降级与垄尾 `BOTH_LOST` 急停（**当前禁用**：生成世界里有杂株挡住右侧缺口，机器人进不了缺口；修好世界后再启用）
- `TC-06`：数据断流 / 电机堵转看门狗
- `TC-07`：纯横移，验证跳过中心线对齐与旋转预检、只使用 Y 轴
- `TC-08`：纯原地旋转，验证只使用 Z 轴且到位后位置不漂移
- `TC-09`：平移加最终偏航，验证 `temp_odom` 锁存后旋转不混轴
- `TC-10`：目标预检拒绝，默认用超出 `max_goal_x` 的目标；换 `--frame-id map --expect-reason INVALID_FRAME` 可校验非法坐标系
- `TC-11`：前向走廊有障碍，在 `blueberry_rows_front_obstacle.world` 中拒绝前进
- `TC-13`：仅第二路雷达掉线，验证系统安全收敛且保持单轴互斥
- `TC-14`：y 方向目标超限（`max_goal_y`），验证拒绝且零运动
- `TC-15`：非有限数值目标（NaN），验证 `INVALID_NUMBER` 且零运动
- `TC-23`：换轴期间速度反馈恒 0，验证 `AXIS_SWITCH_TIMEOUT`
- `TC-24`：运动中停止感知发布，验证 `PERCEPTION_UNAVAILABLE` 急停
- `TC-12`：1 m 纯直线，验证无横移时的 `MOVE_X` 精度
- `TC-30` / `TC-30-neg`：纯原地旋转到 ±3.0 rad（接近 π），验证偏航绕回与单轴约束
- `TC-31`：纯倒车 1.0 m，验证反向 `temp_odom` 积分与后向走廊预检
- `TC-02-large-yaw`：平移 + 大偏航（`2.0, 0.20, 1.57`），暴露组合偏航误差
- `TC-28`：运动中丢弃融合点云，验证感知回退到单 `/scan` 并继续到点
- `TC-33`：前进途中重发横移目标，验证抢占、`temp_odom` 重置且不混轴
- `TC-32-rotate` / `TC-32-translate`：注入 `vel_noise_std` 与 `vel_delay_ms`，验证旋转/平移在噪声和延迟下仍能收敛
- `TC-05-single-side` / `TC-05-row-end`：缺株降级与垄尾急停子用例（**当前禁用**，原因同 TC-05）

预检矩阵与感知异常用例（复用 `TC-10` / `TC-15` 等 runner 分支）：

- `TC-16`：`blueberry_rows_rear_contact.world` 中后保险杠贴障碍，验证倒车目标被 `REAR_BLOCKED` 拒绝
- `TC-17`：`has_rear_scan:=false` 时倒车目标直接被 `NO_REAR_SCAN` 拒绝
- `TC-18`：`blueberry_rows_front_contact.world` 中前保险杠贴障碍，验证前进目标被 `FRONT_BLOCKED` 拒绝
- `TC-19` / `TC-20`：通过 `/sim/force_left_wall` / `/sim/force_right_wall` 覆盖 `d_L` / `d_R`，验证原地旋转前检查触发左右墙 `ROTATION_*_WALL_BLOCKED`
- `TC-21`：通过 `/sim/force_goal_scan_stale` 让目标预检看到过期扫描时间（运行期看门狗仍正常），验证目标以 `SENSOR_TIMEOUT` 拒绝而不是盲目行驶
- `TC-22-left` / `TC-22-right`：覆盖 `envelope.left_clear` / `right_clear`，验证横移过程中触发 `SIDE_CLEARANCE_LEFT` / `SIDE_CLEARANCE_RIGHT`
- `TC-25`：覆盖 `CONF_SLOW`（`speed_scale=0.5`），验证降速但仍能到点
- `TC-26`：运动中覆盖 `CONF_STOP`，验证 `SAFETY_STOP` 且零速
- `TC-27`：运动中覆盖 `WIDTH_ABNORMAL`，验证 `SAFETY_STOP` 且零速
- `TC-34`：运动中临时覆盖前向包络为 0，验证 `MOVE_X` 暂停，解除后继续完成同一目标
- `TC-35`：横移全程订阅 `/lidar/points_fused` 统计基座原点到障碍的最小距离，验证最小净空 ≥ 0.15 m

用例规格为 14 列：`output|case|world|spawn_x|spawn_y|goal_x|goal_y|goal_yaw|fault|frame_id|expect_reason|noise|delay|rear`。`noise` / `delay` 会作为 `vel_noise_std:=` / `vel_delay_ms:=` 传给 launch；`rear` 会作为 `has_rear_scan:=` 传给 launch；留空则使用 launch 默认值（`0.005` / `20.0` / `true`）。

感知异常覆盖服务由 `row_perception` 提供：`/sim/force_conf_slow`、`force_conf_stop`、`force_width_abnormal`、`force_side_left`、`force_side_right`、`force_left_wall`、`force_right_wall`、`force_front_blocked`。它们只修改发布前的观测副本，不改变真实点云。

`SENSOR_MISSING`（`scan_time` / `vel_time` 从未建立）在节点运行流程中会先被 `WAITING_SENSORS` 拦截，无法通过仿真目标复现，因此只在 `test_goal_check.py` 中做单元测试；`SENSOR_TIMEOUT` 由 `TC-21` 通过导航节点的 `/sim/force_goal_scan_stale` 测试钩子覆盖（只让预检看到过期时间戳，不触发运行期 `SCAN_TIMEOUT`）。

`TC-04` 使用 `blueberry_rows_obstacle.world` 中的侧向障碍，专测横移扫掠矩形预检；`TC-11` 使用仅前向障碍的世界，避免侧向障碍干扰垄线感知。`run_fusion_diagnostics.sh` 通过 `laser_alias_offsets` 给第二路 TF 人为加 0.1 m 横向偏置，输出 `test_results/fusion_summary.json` 对比感知均值漂移与抖动。

所有用例都会统计 `/cmd_vel` 的单轴互斥情况，结果中的 `axes` 与 `axis_violations` 可用于核对“任意时刻只有一个轴非零”。

结果文件见 `test_results/TC-*.json` 与 `test_results/summary.json`。

## 设计文档

- `design_docs/code_artifact.md`：系统约束、话题接口、参数表与核心算法设计
- `design_docs/gazebo.md`：仿真世界、机器人平台、桥接节点与验收用例设计
