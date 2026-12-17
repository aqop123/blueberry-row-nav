# 田垄导航项目交接说明（供新增功能的 Agent 阅读）

> 适用范围：`/home/cersei/blueberry_row_nav_spec_ws/src/blueberry_row_navigation` 及其上下游包。
> 目标：让接手者在**不读完全部源码**的前提下，理解系统边界、数据契约、状态机与扩展点，避免破坏既有强约束。
> 配套原始规格：`design_docs/code_artifact.md`、`gazebo.md`、`laser_merge.md`、`y-axis.md`。

---

## 1. 一句话定位与不可破坏的硬约束

这是一个**蓝莓果园单垄无图自主导航**系统：不依赖全局地图、SLAM、Costmap 或外部里程计，只用 2D 雷达感知垄边，用底盘三轴**实际速度反馈**维护临时局部位姿，并驱动全向底盘沿垄行走。

三条必须遵守的硬约束：

1. **单轴分时互斥**：任意控制周期 `/cmd_vel` 的 `x / y / angular.z` 只能有一个非零。换轴必须经过 `AXIS_SWITCH` 并由实际速度反馈确认，不能直接切命令。
2. **目标是一次性相对增量**：`/custom_goal`（`frame_id` 必须为 `base_link`）表示**接收瞬间 t0** 车体坐标系下的 `(x, y, yaw)` 增量。通过预检后锁存到 `temp_odom`，后续旋转后**不得**重新解释该目标。
3. **控制位姿只来自 `TempOdom + feedback_vel`**：RViz 里的 `temp_odom` 显示帧不是定位源；感知节点也不做去畸变/定位。

---

## 2. 工作空间结构与依赖

`src/` 下有 4 个 ROS 2 包：

| 包 | 角色 | 与本包的关系 |
| --- | --- | --- |
| `blueberry_row_navigation` | **导航核心**（本文重点） | 感知 / 预检 / 临时里程计 / 状态机 / 编排 / 可视化 |
| `blueberry_sim_bringup` | Gazebo 仿真与验收 | 启动本包节点、桥接雷达与速度、提供 `/sim/*` 注入服务与 `sim_test_runner` |
| `laser_bridge` | 真实雷达 TCP 桥 + 双雷达融合 | 产出 `/lidar/points_fused`（`base_link`，PointXYZRGB），本包只消费该约定 |
| `virtual_maize_field` | 蓝莓垄道世界生成 | 只提供仿真世界，代码无直接依赖 |

注意：`common / perception / goal_check / odom / controller` **不是独立 ROS 包**，而是 `blueberry_row_navigation` 内部的 Python 子包。

核心包源码树：

```text
src/blueberry_row_navigation/
├── blueberry_row_navigation/
│   ├── params.py                # 聚合全部参数规格（declare_all）
│   ├── navigation_node.py       # 编排节点 row_navigation
│   ├── visualization_node.py    # 可视化节点 row_navigation_viz
│   ├── common/
│   │   ├── geometry.py          # scan/cloud 投影、RANSAC、包络、角度工具
│   │   ├── types.py             # RowObservation / GoalCheckResult / BodyErrors / ControlOutput
│   │   ├── status.py            # NavState / Reason 枚举（唯一状态与原因来源）
│   │   ├── serialization.py     # /row/observation 的 JSON 编解码（NaN/Inf 安全）
│   │   ├── params.py            # 参数规格定义与合并
│   │   └── testing.py           # make_scan() 测试夹具
│   ├── perception/
│   │   ├── perception.py        # RowPerception 纯算法
│   │   ├── perception_node.py   # row_perception ROS 包装 + 测试注入服务
│   │   └── params.py
│   ├── goal_check/
│   │   ├── goal_check.py        # GoalCheck.check() 八项预检
│   │   ├── envelope.py          # 前向走廊 / 横移扫掠判定
│   │   └── params.py
│   ├── odom/
│   │   ├── odom.py              # TempOdom 积分与误差投影
│   │   └── params.py
│   ├── controller/
│   │   ├── state_machine.py     # NavigationStateMachine（相位/换轴/看门狗/限速）
│   │   └── params.py
│   ├── config/params.yaml
│   ├── launch/navigation.launch.py
│   └── test/
```

`setup.py` 注册 3 个入口：`row_perception`、`row_navigation`、`row_navigation_viz`。

---

## 3. 节点与数据流

```text
双雷达 /scan_0,/scan_1 ──laser_bridge──> /lidar/points_fused (base_link)
                                     │
                 ┌───────────────────┴────────────────┐
                 v                                    v
          row_perception                        row_navigation
          (优先融合点云，超时回退 /scan)          (订阅点云/scan 仅用于预检几何)
                 │ /row/observation (JSON)             │
                 └──────────> row_navigation ──────────┤
                              + /custom_goal            │
                              + /feedback_vel[_stamped] │
                                      │                 │
                              /cmd_vel (单轴)    /navigation/state (JSON)
                                      │
                       底盘 / 仿真 → 速度反馈闭环

row_navigation_viz：只订阅 /row/observation、/navigation/state，发布 Marker 和显示用 temp_odom 锚点
```

**生产链路输入是 `/lidar/points_fused`**（PointXYZRGB，按雷达来源着色）；单 `/scan` 只是单测/兼容回退：仅当融合点云超过 `cloud_timeout`（默认 0.30 s）时，`row_perception` 才用 `laser_x/y/yaw_offset` 把单 scan 投到 `base_link`。感知节点不序列化原始点集到观测 JSON；`row_navigation` 在**新目标到达时**从最新点云/scan 重新投影点用于几何预检。因此新增依赖新鲜点云的检查要走导航节点这条路径。

### 3.1 话题接口

| 话题 | 类型 | 方向 | 说明 |
| --- | --- | --- | --- |
| `/lidar/points_fused` | `PointCloud2` | 订阅（感知+导航） | 主输入，必须在 `base_link` |
| `/scan` | `LaserScan` | 订阅 | 回退输入 / 测试兼容 |
| `/row/observation` | `String` (JSON) | 感知发布 | 垄边、置信度、包络、感知码、speed_scale |
| `/custom_goal` | `PoseStamped` | 导航订阅 | t0 相对目标，`frame_id=base_link` |
| `/feedback_vel` / `/feedback_vel_stamped` | `Twist` / `TwistStamped` | 导航订阅 | 实际速度，后者可按采样时刻积分 |
| `/cmd_vel` | `Twist` | 导航发布 | 严格单轴互斥 |
| `/navigation/state` | `String` (JSON) | 导航发布 | `state`、`reason`、telemetry、`cmd`、`goal_seq` 等 |
| `/row/centerline`、`/row/left_boundary`、`/row/right_boundary` | `Marker` | viz 发布 | 仅可视化 |

### 3.2 服务（测试钩子，已固化在节点里）

- `row_perception`（`std_srvs/SetBool`）：`/sim/drop_perception`、`/sim/drop_cloud`、`/sim/force_conf_slow`、`/sim/force_conf_stop`、`/sim/force_width_abnormal`、`/sim/force_side_left`、`/sim/force_side_right`、`/sim/force_left_wall`、`/sim/force_right_wall`、`/sim/force_front_blocked`。这些只改写**发布前的观测副本**，不改真实点云。
- `row_navigation`：`/sim/force_goal_scan_stale`（只让预检看到过期 scan 时间，不触发运行期 `SCAN_TIMEOUT`）。
- `blueberry_sim_bringup` 桥接层：`/sim/drop_feedback`、`/sim/drop_scan`、`/sim/drop_scan1`、`/sim/simulate_stall`。

新增仿真用例优先复用这些钩子，不要为测试另开生产逻辑分支。

---

## 4. 核心模块职责与关键算法

### 4.1 `common/` —— 纯数据结构与几何

- `geometry.py`
  - `scan_to_base()`：按雷达外参把 `LaserScan` 投到 `base_link`。
  - `cloud_to_base()`：从 `PointCloud2` 读取有限 x/y 点，假定已在 `base_link`。
  - `fit_line_ransac()`：**法向式直线** `nx*x + ny*y = rho`，支持水平/垂直及任意接近行方向（受 `max_line_angle_deg` 约束）；两轮最小二乘精拟合；`LineFit.angle` 是无向角度（周期 pi）。
  - `compute_envelope(points, params, y_offset=0)`：车体矩形内点忽略；输出 `front/rear/left_clear/right_clear/rot_min/rot_radius`；`y_offset` 用于模拟“先横移后前进”的位姿。
- `types.py`：`RowObservation`（含 `d_C/d_L/d_R/heading_error/confidence/percep_code/left_valid/right_valid/centerline_valid/envelope/points/speed_scale`）、`GoalCheckResult`、`BodyErrors(ex,ey,eyaw)`、`ControlOutput`。
- `status.py`：`NavState`、`Reason` 两个 str 枚举，是 JSON 中状态/原因的唯一来源，新增原因必须先加到这里。
- `serialization.py`：观测 JSON 协议，保证 NaN/Inf 安全。

**符号约定（极易出错）**：`d_C > 0` 表示中心线在车体**左侧**，即机器人偏右，应输出 `+vy` 回中心；`heading_error` 是**无向**直线角度误差，必须按周期 pi 处理。

### 4.2 `perception/` —— 垄行感知

`RowPerception.update()` 流程：

1. ROI 裁剪（`roi_x_min/max`、`|y| <= row_width/2 + roi_y_margin`），按 `lr_split_deadzone` 分左右。
2. 左右分别 RANSAC；若双边不平行或宽度异常，用 `_fit_pair_from_all()` 在全点集上找两条平行且分列车体两侧的线，支持车体相对垄行接近 90° 的初始姿态。
3. 双边有效：`heading = mean_angle(left,right)`，`d_C = (rho_left + rho_right)/2`，`corridor_width = rho_left - rho_right`。
4. 单边退化：左线有效则 `d_C = rho_left - row_width/2`（`RIGHT_LOST`）；右线有效则 `d_C = rho_right + row_width/2`（`LEFT_LOST`），乘 `single_side_conf_penalty`。
5. EMA 平滑 `d_C` 与 `heading`（heading 按周期 pi 做差，避免 ±pi/2 跳变）。
6. 置信度分级：`CONF_SLOW`（<`conf_slow_thresh`）→ `speed_scale=degraded_speed_scale`；`CONF_STOP`（<`conf_stop_thresh`）；另有 `WIDTH_ABNORMAL`、`BOTH_LOST`。

### 4.3 `odom/` —— 临时局部里程计

`TempOdom` 从实际速度积分（梯形法），含死区 `vel_deadband` 与滑移系数 `k_slip_x/y/yaw`：

```text
psi   += 0.5*(prev_wz + slip_wz)*dt
vx_t   = cos(psi)*slip_vx - sin(psi)*slip_vy
vy_temp= sin(psi)*slip_vx + cos(psi)*slip_vy
x/y   += 0.5*(prev + current)*dt
```

- `reset(x,y,yaw)` 在目标接受瞬间锁存目标、清零位姿；`deactivate()` 停用。
- `gating_ok=False` 时冻结积分并清空上一帧速度，避免换轴/暂停期间漏算或突跳。
- `body_errors()` 把锁存在 `temp_odom` 的目标投影回当前 `base_link`，得到 `ex/ey/eyaw`——**所有相位误差都以它为准（ALIGN_CENTERLINE 例外，用感知 heading_error）**。
- 若 `/feedback_vel_stamped` 可用，导航节点按样本自身时间戳计算 `dt`，而非控制周期。

### 4.4 `goal_check/` —— 行驶前八项预检

`GoalCheck.check()` 顺序：

1. `frame_id` 去掉前导 `/` 后必须是 `base_link`；四元数归一化转 yaw；数值必须有限 → 否则 `INVALID_FRAME / INVALID_NUMBER`。
2. 零目标（x/y/yaw 均在容差内）直接接受并 `zero_motion=True`，不自动回正。
3. scan/vel 时效（`SENSOR_MISSING / SENSOR_TIMEOUT`）；有平移还要求感知可用且中心线有效。
2+3 之后的几何检查使用导航节点注入的**新鲜点**：若有 `observation.points` 用 `compute_envelope()`，否则回退到观测里序列化的包络。
4. 单次行程上限：`|dx| <= max_goal_x`、`|dy| <= max_goal_y`。
5. 前向包络 + 前向走廊（因执行顺序是先 Y 后 X，用 `y_offset=dy` 评估横移后位姿）。
6. 倒车：`has_rear_scan` 与后向包络。
7. 当前位姿下的完整横移扫掠矩形。
8. 旋转扫掠圆与左右垄壁距离。**纯横移（无前向分量）跳过本检查**，因为不会原地旋转。

其中第 5/7/8 项受 `envelope_stop_enabled` 开关控制（`NO_REAR_SCAN` 不受控）。默认 `envelope_stop_enabled=false`，即 LiDAR 点不触发这些硬拒绝；但前向**线性降速**和枝叶降速仍然生效。

### 4.5 `controller/` —— 单轴分时状态机

状态（见 `common/status.py`）：

```text
IDLE → GOAL_CHECK → [AXIS_SWITCH] → ALIGN_CENTERLINE(Z)
                                   → SHIFT_Y(Y) → MOVE_X(X) → FINAL_YAW(Z)
                                   → SETTLING → IDLE(GOAL_REACHED)
任意阶段异常 → SAFETY_STOP + reason（命令全零，保持到新目标抢占）
```

相位到轴映射：`ALIGN_CENTERLINE→Z`、`SHIFT_Y→Y`、`MOVE_X→X`、`FINAL_YAW→Z`。

**相位队列生成**（`accept_goal()`）：

- 有平移：若 `|x|>x_tol` 且 `|heading_error|>yaw_tol` → 加 `ALIGN_CENTERLINE`；再加 `SHIFT_Y`、`MOVE_X`。
  - **纯横移跳过 `ALIGN_CENTERLINE`**（没有前向分量时原地旋转无意义）。
- 最终偏航误差超容差 → 追加 `FINAL_YAW`；纯旋转只进 `FINAL_YAW`。
- 相邻相位轴不同 → 先 `AXIS_SWITCH`。

**AXIS_SWITCH**：`begin_axis_switch()` 直接给新轴 `sign(error)*v_min`（底盘约定“必须收到新轴非零速度才真正换轴”），其余两轴零。确认条件：实际反馈在新轴方向 `actual*direction >= axis_switch_move_thresh` 且连续 `axis_switch_confirm_frames` 帧成立；超时 → `AXIS_SWITCH_TIMEOUT`。确认期间位移已积分，不漏算。

**各相位控制律**：

- `ALIGN_CENTERLINE`：`wz = kp_yaw*heading_error - kd_yaw*wz_actual`，乘 `speed_scale`；到位 `|heading_error|<=yaw_tol`。
- `SHIFT_Y`：使用 LiDAR 融合横向误差（见下），`vy = kp_y*e_y*speed_scale`。
- `MOVE_X`：误差取 `odom.body_errors().ex`，制动曲线
  `v = min(vx_max, kp_x*|ex|, sqrt(2*decel_x*max(|ex|-x_tol,0)))`；终点附近允许低于 `vx_min` 平滑趋零；若 `|heading_error| > realign_yaw_thresh` 且剩余距离够，队列前插入 `ALIGN_CENTERLINE, MOVE_X` 重新对齐；再乘前向降速、枝叶限速，最后经 `acc_limit*dt` 速率限制。
- `FINAL_YAW`：`wz = kp_yaw*eyaw - kd_yaw*wz_actual`。注意运行时旋转圆盘检查在此处**不受 `envelope_stop_enabled` 门控**（与预检不同），改动前需确认是否有意为之。

**SHIFT_Y 的 LiDAR 融合（方案 A）**：`goal.y` 保持 t0 相对位移语义，接目标时锁存 `d_C0`：

```text
e_lidar = d_C - d_C0 + goal_y
e_odom  = errors.ey
e_fused = e_odom + clamp(K_C*(e_lidar - e_odom), ±L_C)
```

仅当 `y_lidar_weight>0`、`d_C0` 存在、双边有效、置信度足够、航向对齐、分数有限且 `|e_lidar-e_odom| <= y_lidar_divergence_limit` 时启用，否则回退纯里程计（`K_eff=0`）。当前 `y_lidar_weight=0.4`。

**SETTLING**：相位队列耗尽后保留最后一条命令，按 `acc_limit` 斜坡降到零；零命令实际发出后才锁存停车位姿。`settle_frames` 帧速度低于阈值或超时后复核 x/y/yaw；超差则选归一化误差最大的相位修正，最多 `settle_max_corrections` 次。telemetry 中的 `stop_travel` 是零速命令发出后由反馈积分出的实际滑行距离，调 `decel_x/acc_limit` 时要看这个值。

**看门狗（优先级最高）**：`scan_ok` → `SCAN_TIMEOUT`；`vel_ok` → `VEL_TIMEOUT`；感知相位 `percep_ok=False` → 使用 `percep_code`；无观测/观测过期 → `PERCEPTION_UNAVAILABLE`；换轴超时 → `AXIS_SWITCH_TIMEOUT`；有命令但对应轴速度长期过低 → `STALL`；横移侧向净空不足（旧包络开关开启时）→ `SIDE_CLEARANCE_LEFT/RIGHT`。`SAFETY_STOP` 可被新目标抢占。

### 4.6 预检拒绝原因速查

```text
1 frame/base_link + 数值有限      → INVALID_FRAME / INVALID_NUMBER
2 零目标                         → accepted + zero_motion（无需传感器）
3 scan/vel 时效 + 感知可用性       → SENSOR_MISSING / SENSOR_TIMEOUT / PERCEPTION_UNAVAILABLE
4 单次行程上限                    → GOAL_LIMIT_EXCEEDED
5 前向包络/走廊（横移后位姿）      → FRONT_BLOCKED / FRONT_CORRIDOR_BLOCKED
6 倒车能力与后向包络               → NO_REAR_SCAN / REAR_BLOCKED
7 当前位姿横移扫掠矩形             → LATERAL_SWEEP_BLOCKED
8 旋转扫掠圆与左右垄壁             → ROTATION_DISC/LEFT_WALL/RIGHT_WALL_BLOCKED
```

**纯横移设计约定**：`x≈0` 时跳过 `ALIGN_CENTERLINE`，因此第 8 项旋转预检也跳过；只有目标含前向分量（`|x|>x_tol`）或显式 yaw 才做对齐与旋转安全检查。

---

## 5. 参数与配置入口

- 主配置：`src/blueberry_row_navigation/config/params.yaml`（`row_navigation` 与 `row_navigation_viz` 两段）。
- 仿真调参：`src/blueberry_sim_bringup/config/sim_nav_params.yaml`。
- `launch/navigation.launch.py`：`row_perception` 只用 `node_overrides(nav_section)` 过滤后的参数；`row_navigation` 用完整 YAML（它声明全部参数）。新增参数时必须同步：参数规格文件 + YAML + 使用处，否则节点会因未声明参数报错。

关键默认（基础 YAML）：

| 类别 | 代表参数 |
| --- | --- |
| 输入/频率 | `fused_cloud_topic`、`reference_scan_topic`、`cloud_timeout=0.30`、`control_rate=20.0` |
| 感知 | `row_width=1.50`、`roi_x_min/max=0.25/3.50`、`ransac_iters=30`、`ransac_dist_thresh=0.06`、`ema_alpha=0.35` |
| 安全开关 | `envelope_stop_enabled=false`、`front_slow_enabled=true`、`front_min_speed_ratio=0.25`、`plant_slow_enabled=true` |
| 车体包络 | `robot_half_width=0.26`、`robot_half_length=0.35`、`rotation_safety_margin=0.05` |
| 目标上限 | `max_goal_x=10.0`、`max_goal_y=0.80` |
| 控制/容差 | `vx_max=0.45`、`vy_max=0.25`、`wz_max=0.45`、`x_tol=0.02`、`y_tol=0.015`、`yaw_tol=0.025`、`decel_x=0.30` |
| 换轴/看门狗 | `axis_switch_move_thresh=0.02`、`axis_switch_confirm_frames=2`、`axis_switch_timeout=5.0`、`scan_timeout=0.30`、`vel_timeout=0.25`、`stall_timeout=0.50` |

仿真 YAML 的差异：`control_rate=10.0`、`row_width=1.70`、ROI `0.05~4.00`、RANSAC 更宽松、`max_goal_x=15.0`、`max_goal_y=1.50`、`vx/vy_min=0.03`、`temp_odom_frame="temp_odom"`。

**`envelope_stop_enabled=false` 是当前默认**：LiDAR 点不触发前向/侧向/倒车停车及多数预检硬拒绝，但仍保留前向线性降速、枝叶降速、感知异常停车、`FINAL_YAW` 运行时旋转圆盘检查。新增“靠点云停车/拒绝”的功能时，先确认是否应该受这个总开关约束。

---

## 6. 测试与验收

### 6.1 单元/集成测试

```bash
source /opt/ros/humble/setup.bash
cd /home/cersei/blueberry_row_nav_spec_ws
colcon build --symlink-install && source install/setup.bash
colcon test --packages-select blueberry_row_navigation && colcon test-result --verbose
# 或：python3 -m pytest src/blueberry_row_navigation/test -v
```

`test/` 下 11 个测试文件覆盖：几何 RANSAC/包络、感知退化与 90° 行方向、八项目标预检、TempOdom 积分与投影、JSON 序列化、`test_state_machine.py`（相位序列、换轴、SETTLING、制动曲线、限速、看门狗、LiDAR 融合门控）、`test_node_integration.py`（rclpy 闭环）、可视化、flake8/pep257。

### 6.2 仿真验收

```bash
ros2 launch blueberry_sim_bringup sim_row_nav.launch.py headless:=true rviz:=false
ros2 run blueberry_sim_bringup sim_test_runner --case TC-07 --goal-y -0.30 --output test_results/TC-07.json
./run_sim_acceptance.sh [TC-xx ...]
```

`sim_test_runner` 发布 `/custom_goal`，调用 `/sim/*` 注入故障，统计 `/cmd_vel` 的 `axes` / `axis_violations`，并核对停止位姿与 `stop_travel`。用例规格为 14 列：`output|case|world|spawn_x|spawn_y|goal_x|goal_y|goal_yaw|fault|frame_id|expect_reason|noise|delay|rear`。

典型用例：TC-01 静止、TC-02 组合位移精度、TC-07 纯横移、TC-08 纯旋转、TC-10 预检拒绝、TC-11 前向障碍、TC-23 换轴超时、TC-24 感知断流、TC-28 融合点云丢弃后回退、TC-33 目标抢占、TC-35 横移净空统计。详见根目录 `README.md`。

**已知基线问题**：`test_results/acceptance_run.json` 记录 40/41 通过，`TC-02` 纵向误差约 `0.0778 m` 超过 `0.05 m` 阈值；`TC-05` 系列因世界里有杂株遮挡缺口而暂时禁用。修改终点控制或里程计时务必对比这些基线。

---

## 7. 给新增功能 Agent 的实操建议

1. **先定位改动属于哪一层**：纯算法放 `common/感知/odom/controller` 的纯类里，ROS I/O 只留在 `*_node.py`；这样可单测且不动状态机外部行为。
2. **新增状态或原因**：先改 `common/status.py`，再补 `/navigation/state` JSON 消费者（viz、sim runner）的解析。
3. **新增参数**：同时改对应 `params.py` 规格、`config/params.yaml`、`sim_nav_params.yaml`（如需仿真覆盖）和 `launch/navigation.launch.py` 的参数传递；`row_perception` 只接收 `node_overrides()` 过滤出的参数。
4. **不要绕过 `set_axis_command()` / `command_minimum()`**：速度下限、加速度限幅和单轴互斥都在这里；直接写 `control_output` 会破坏硬约束。
5. **新目标几何检查用导航节点里的新鲜点**，不要只看 `/row/observation` 里序列化的包络。
6. **`d_C` 与 `errors.ey` 参考系不同，不能直接相加**；参照 `shift_y_fused_error()` 用 `d_C0` 转相对量后再融合。
7. **`temp_odom` 显示帧只能由 `row_navigation_viz` 在 `goal_seq` 变化时锚定**，不能作为控制输入；仿真前清理残留节点，否则多个节点同时发布 `odom→temp_odom` 会导致 RViz 跳帧。
8. **测试注入服务是既有契约**：新增仿真用例优先组合 `/sim/*`，不要为测试在生产流程里加专用分支。
9. **打包注意**：`package.xml` 目前未显式声明代码实际用到的 `std_srvs` 与 launch 中的 `yaml` 依赖；若新增功能依赖新消息/服务包，记得补 `depend`。
10. **验证顺序**：`colcon test --packages-select blueberry_row_navigation` → 相关 TC 单用例 → `run_sim_acceptance.sh` 全量基线对比。

---

## 8. 相关文档索引

- `design_docs/code_artifact.md`：原始开发规格（约束、接口、参数、算法）。
- `design_docs/gazebo.md`：仿真世界、平台、桥接与验收设计。
- `design_docs/laser_merge.md`：双雷达融合与外参。
- `design_docs/y-axis.md`：SHIFT_Y 方案讨论；**当前代码采用方案 A**（`goal.y` 保持 t0 相对位移语义）。
- 根目录 `README.md`：运行命令、话题表、全部 TC 用例说明。
