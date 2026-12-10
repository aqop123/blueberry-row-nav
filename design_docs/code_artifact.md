# 蓝莓果园单垄无图自主导航系统开发规格书（ROS 2）

## 1. 任务背景与系统约束（Development Constraints）

### 1.1 应用场景与前提

* **目标场景：** 蓝莓果园单垄间自主导航。由于垄间纵向特征高度重复且枝叶随风晃动，不使用全局激光 SLAM、不构建全局地图、不使用局部/全局代价地图（Costmap），也不订阅外部里程计（`/odom`）。

* **地形前提：** 蓝莓垄间行驶路面相对平坦，无需考虑车身俯仰角变化引起的 2D 雷达扫地噪点补偿。

* **软件环境：** ROS 2（Humble / Foxy）。

### 1.2 核心硬件与运动学约束（CRITICAL）

1. **传感器与反馈：** 仅依赖单线 2D LiDAR（`/scan`）与底盘三轴实际速度反馈（`/feedback_vel`，包含 $v_{x,\text{act}}, v_{y,\text{act}}, \omega_{z,\text{act}}$）。

2. **严格单轴分时互斥：** 底盘为全向移动底盘，但底层驱动器**同一时刻仅允许运动一个轴**。在任意控制周期发布的 `/cmd_vel` 中，`linear.x`、`linear.y`、`angular.z` **有且仅有一个非零**，其余两轴必须严格置为 `0.0`。

3. **主动下发新轴速度触发换轴（`AXIS_SWITCH`）：** 底层底盘**必须收到新运动轴的非零速度指令才会执行物理换轴**（下发全零指令不会触发换轴）。切换运动轴时，直接下发目标新轴的初始非零速度指令，通过实时监测底盘实际反馈速度是否产生对应方向的物理移动来判定换轴成功；一旦检测到目标轴产生可信实际速度即刻开启位姿积分，消除换轴确认期间的位移漏算。

4. **临时局部参考系（`temp_odom`）锁存与执行优先级：**

   * 收到 `/custom_goal`（强制校验 `frame_id == "base_link"`）瞬间，**仅在接收时刻将其解释一次**为接收瞬间机器人坐标系 `base_link(t_0)` 下的目标增量 $(\Delta x, \Delta y, \Delta\psi)$，并立即冻结 $t_0$ 时刻的 `base_link` 建立固定局部参考坐标系 `temp_odom`，将目标直接 1:1 锁存为 `temp_odom` 中的静止目标位姿 $(x_G, y_G, \psi_G) = (\Delta x, \Delta y, \Delta\psi)$。

   * 运行期间通过 `/feedback_vel` 经航向旋转矩阵变换后积分维护机器人在 `temp_odom` 中的实时位姿 $(x(t), y(t), \psi(t))$，再逆投影至当前 `base_link` 计算各单轴剩余误差，彻底避免旋转后 X/Y 坐标轴错乱。

   * **零位移指令（如 `(0.0, 0.0, 0.0)`）：** 三轴输出严格保持 `0.0`，车体完全静止不动，不触发自动回正，直接返回完成。

   * **含平移动作指令（**$|\Delta x| > \epsilon_x$ **或** $|\Delta y| > \epsilon_y$**）：** 优先通过纯 Z 轴旋转将车头正前方对齐 2D 雷达拟合出的垄间中心线方向，随后按 **纯 Y 轴横移** $\rightarrow$ **纯 X 轴直行** $\rightarrow$ **纯 Z 轴附加偏航** 的顺序分轴执行；直行途中若偏角超限，优先暂停直行并插队重对齐中心线方向。

   * **纯原地旋转指令（**$|\Delta x| \le \epsilon_x, |\Delta y| \le \epsilon_y, |\Delta\psi| > \epsilon_\theta$**）：** 跳过中心线自动对齐，直接切换至 Z 轴执行用户指定的相对偏航角 $\Delta\psi$。

## 2. 系统架构与 ROS 2 话题接口

### 2.1 数据流拓扑

```
┌────────────────────┐     ┌───────────────────────────────────────────────┐
│ /scan (LaserScan)  │────►│ 1. 全参数化几何感知与异常分级模块            │
└────────────────────┘     │  • laser_<idx>_link → base_link 外参变换      │
                           │  • 参数化矩形 ROI 裁剪与左右点云死区分离       │
┌────────────────────┐     │  • RANSAC 双边拟合 + 有符号垂直距离 d_C 解算   │
│ /feedback_vel      │──┐  │  • 实测通道宽度 W_meas 校验 + 残差/置信度诊断  │
│ (Twist: 实际三轴速)│  │  │  • 6类感知异常分级处理（历史降速 / 异常急停）  │
└────────────────────┘  │  │  • 前向/后向走廊、横移扫掠包络与旋转圆盘检测    │
                        │  └───────────────────────┬───────────────────────┘
┌────────────────────┐  │                          ▼
│ /custom_goal       │──┼─►┌───────────────────────────────────────────────┐
│ (PoseStamped)      │  │  │ 2. 目标预检、temp_odom 锁存与单轴分时状态机   │
│ frame_id=base_link │  │  │  • GOAL_CHECK: frame_id校验 + 全包络扫掠安全检查│
└────────────────────┘  └─►│  • temp_odom 建系锁存 + 航向旋转实际速度积分  │
                           │  • AXIS_SWITCH: 下发新轴速度 + 实时可信速度积分│
                           │  • ALIGN_CENTERLINE / SHIFT_Y / MOVE_X / YAW   │
                           │  • SAFETY_STOP: 双路断流/换轴超时/堵转看门狗   │
                           └───────────────────────┬───────────────────────┘
                                                   ▼
                           ┌───────────────────────────────────────────────┐
                           │ /cmd_vel (严格单轴非零速度)                    │
                           │ /row/observation (中心线、宽度与诊断指标)      │
                           │ /navigation/state (实时状态、感知码与异常原因) │
                           │ /row/centerline, /row/left_boundary, /right...│
                           └───────────────────────────────────────────────┘

```

### 2.2 话题接口与消息语义规范

| 话题名称 | 消息类型 | 方向 | 坐标系 | 说明 | 
| ----- | ----- | ----- | ----- | ----- | 
| `/scan` | `sensor_msgs/msg/LaserScan` | 订阅 | `laser_<idx>_link` | 原始 2D 激光扫描数据（受断流看门狗监控） | 
| `/feedback_vel` | `geometry_msgs/msg/Twist` | 订阅 | `base_link` | 底盘三轴实际速度反馈 $(v_{x,\text{act}}, v_{y,\text{act}}, \omega_{z,\text{act}})$，话题名可配置 | 
| `/custom_goal` | `geometry_msgs/msg/PoseStamped` | 订阅 | `base_link` | 外部/人工下发的相对位移目标（详见下方业务语义契约） | 
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 发布 | `base_link` | 严格单轴互斥速度指令 | 
| `/row/observation` | 自定义消息或 JSON `String` | 发布 | `base_link` | 实时发布中心线偏角、垂直距离、实测宽度、内点数、拟合残差及置信度 | 
| `/navigation/state` | `std_msgs/msg/String` | 发布 | — | 实时发布当前状态机阶段、感知状态码及停止/拒绝原因 | 
| `/row/centerline` | `visualization_msgs/msg/Marker` | 发布 | `base_link` | 拟合出的垄间中心线位置与方向可视化 | 
| `/row/left_boundary` | `visualization_msgs/msg/Marker` | 发布 | `base_link` | 拟合出的左侧蓝莓垄边线段可视化 | 
| `/row/right_boundary` | `visualization_msgs/msg/Marker` | 发布 | `base_link` | 拟合出的右侧蓝莓垄边线段可视化 | 

#### `/custom_goal` 业务语义契约（CRITICAL）

由于 `geometry_msgs/msg/PoseStamped` 在通用 ROS 语境下通常表示目标点位姿，为消除二义性，本系统严格规定以下协议：

1. **强制坐标系标识：** 消息头 `header.frame_id` **必须严格等于 `"base_link"`**（允许去除首尾斜杠后比对），若为 `"map"`、`"odom"` 或空字符串，节点必须在 `GOAL_CHECK` 中直接拒绝执行并上报坐标系非法错误。

2. **一次性瞬时增量解释：** 消息中的 `pose.position.x`、`pose.position.y` 及由 `pose.orientation` 转换得到的偏航角 `yaw`，**仅在消息接收瞬间** $t_0$ **解释一次**，定义为“相对于接收时刻 `base_link(t_0)` 原点与朝向的目标位置与朝向 $(\Delta x, \Delta y, \Delta\psi)$”。

3. **立即转换锁定：** 解释完成后立即在 $t_0$ 时刻将目标 1:1 锁存为固定局部坐标系 `temp_odom` 下的静止目标位姿 $(x_G, y_G, \psi_G) = (\Delta x, \Delta y, \Delta\psi)$；在后续整个运动与旋转过程中，不再根据变化后的 `base_link` 重新解释原始消息数值。

## 3. 全参数化配置表（ROS 2 Parameters）

**开发要求：** 所有几何窗口、死区阈值、拟合过滤角度、换轴判据、车体包络尺寸及安全阈值均必须声明为 ROS 2 节点参数，禁止在业务逻辑中硬编码。**注意：蓝莓灌木枝叶具有不规则性与穿透性，下表中的 RANSAC 参数（`ransac_iters`、`ransac_dist_thresh`、`ransac_min_inliers` 等）仅为初始基准值，开发阶段必须基于真实果园 `/scan` 数据包进行标定调优，不可直接假设默认值完全适用。**

### 3.1 外参与感知算法参数

| 参数名 | 初始参考值 | 单位 | 说明 | 
| ----- | ----- | ----- | ----- | 
| `feedback_vel_topic` | `"/feedback_vel"` | string | 底盘实际速度反馈话题名称 | 
| `laser_x_offset` | `0.0` | m | 雷达相对 `base_link` 中心的 X 安装偏置 | 
| `laser_y_offset` | `0.0` | m | 雷达相对 `base_link` 中心的 Y 安装偏置 | 
| `laser_yaw_offset` | `0.0` | rad | 雷达相对 `base_link` 中心的安装偏航角 | 
| `row_width` | `1.50` | m | 标称蓝莓垄内侧冠层净宽 $W$ | 
| `roi_x_min` | `0.25` | m | 感知窗口纵向最近距离 | 
| `roi_x_max` | `3.50` | m | 感知窗口纵向最远距离 | 
| `roi_y_margin` | `0.35` | m | 感知窗口横向裕量（裁剪边界为 $\pm(W/2 + \text{roi\_y\_margin})$） | 
| `lr_split_deadzone` | `0.05` | m | 左右点云分离死区（$y > \text{deadzone}$ 为左，$y < -\text{deadzone}$ 为右） | 
| `max_line_angle_deg` | `35.0` | deg | RANSAC 拟合直线允许的最大倾角（过滤横向探出枝条） | 
| `ransac_iters` | `30` | 次 | RANSAC 最大迭代次数（**需结合真实 `/scan` 冠层散乱度标定**） | 
| `ransac_dist_thresh` | `0.06` | m | RANSAC 内点距离容差（**需结合真实蓝莓枝叶蓬松度标定**） | 
| `ransac_min_inliers` | `10` | 个 | 单侧有效拟合所需最少内点数（**需结合真实雷达角分辨率与距离标定**） | 
| `max_fit_rmse` | `0.05` | m | 单侧内点正交拟合均方根残差上限，超过则降低置信度或判为无效 | 
| `parallel_angle_tol_deg` | `12.0` | deg | 左右拟合直线的最大允许夹角差 | 
| `ema_alpha` | `0.35` | — | 中心线偏角与垂直距离的指数滑动平均滤波系数 | 

### 3.2 车体几何包络、感知异常与安全边界参数

| 参数名 | 初始参考值 | 单位 | 说明 | 
| ----- | ----- | ----- | ----- | 
| `width_min` | `1.05` | m | 允许的最小实测通道净宽（低于则报通道过窄异常） | 
| `width_max` | `2.05` | m | 允许的最大实测通道净宽（高于则报通道过宽异常） | 
| `conf_slow_thresh` | `0.55` | — | 感知置信度降速警告阈值 | 
| `conf_stop_thresh` | `0.30` | — | 感知置信度强制停车阈值 | 
| `degraded_speed_scale` | `0.50` | — | 单侧丢失或置信度偏低时的速度缩放比例 | 
| `robot_half_width` | `0.30` | m | 机器人车体半宽 $W_{\text{half}}$ | 
| `robot_half_length` | `0.40` | m | 机器人车体半长 $L_{\text{half}}$（用于后向防撞与旋转外接圆半径计算） | 
| `rotation_safety_margin` | `0.05` | m | 车体旋转扫掠外接圆额外安全余量 $d_{\text{rot\_margin}}$ | 
| `side_stop_dist` | `0.22` | m | 横移时车体侧面到最近蓝莓枝叶的急停净距 | 
| `front_stop_dist` | `0.45` | m | 前进时正前方走廊障碍物急停距离（相对车体前端） | 
| `front_slow_dist` | `1.10` | m | 前进时正前方走廊障碍物开始线性降速距离 | 
| `rear_stop_dist` | `0.45` | m | 倒退（$\Delta x < 0$）时后方走廊障碍物急停距离（相对车体后端） | 
| `rear_slow_dist` | `1.10` | m | 倒退（$\Delta x < 0$）时后方走廊障碍物开始线性降速距离 | 
| `has_rear_scan` | `true` | bool | 2D 雷达是否覆盖车体后方视场（为 `false` 时禁止执行 $\Delta x < 0$ 倒退指令） | 
| `max_goal_x` | `10.0` | m | 单次允许下发的最大纵向位移绝对值 | 
| `max_goal_y` | `0.80` | m | 单次允许下发的最大横向位移绝对值 | 
| `goal_corridor_x_max` | `3.50` | m | 目标预检前向走廊最远检查距离，与感知 `roi_x_max` 解耦；仿真配置为 `4.00` | 

### 3.3 单轴控制、换轴检测与看门狗参数

| 参数名 | 初始参考值 | 单位 | 说明 | 
| ----- | ----- | ----- | ----- | 
| `vx_max` / `vy_max` / `wz_max` | `0.45` / `0.25` / `0.45` | m/s, rad/s | X / Y / Z 单轴最大允许速度 | 
| `vx_min` / `vy_min` / `wz_min` | `0.08` / `0.06` / `0.08` | m/s, rad/s | X / Y / Z 单轴最小启动速度（克服静摩擦） | 
| `acc_limit` | `0.50` | m/s², rad/s² | 单轴指令变化率上限，满足 \|v_cmd,k − v_cmd,k−1\| ≤ acc_limit·Δt | 
| `decel_x` | `0.30` | m/s² | `MOVE_X` 终点恒定减速度，制动曲线 v_brake = √(2·decel_x·max(\|e_x\|−x_tol, 0)) | 
| `kp_yaw` / `kd_yaw` | `1.50` / `0.25` | — | 航向对齐比例与实际角速度阻尼增益 | 
| `kp_x` / `kp_y` | `1.00` / `1.20` | — | 纵向与横向剩余位移比例增益 | 
| `k_slip_x` / `k_slip_y` / `k_slip_yaw` | `1.00` / `1.00` / `1.00` | — | 三轴实际速度梯形积分滑移标定系数 | 
| `vel_deadband` | `0.01` | m/s, rad/s | 实际反馈速度零漂死区过滤阈值 | 
| `x_tol` / `y_tol` / `yaw_tol` | `0.02` / `0.015` / `0.025` | m, rad | 三轴到位容差死区 | 
| `realign_yaw_thresh` | `0.055` | rad | 直行途中触发中心线重对齐的偏角阈值 | 
| `axis_switch_move_thresh` | `0.02` | m/s, rad/s | 判定目标轴产生可信实际移动并开启积分的速度阈值 | 
| `axis_switch_confirm_frames` | `2` | 帧 | 连续满足换轴移动速度阈值的确认帧数 | 
| `axis_switch_timeout` | `1.50` | s | 下发新轴指令后未检测到移动的换轴超时急停时间 | 
| `scan_timeout` | `0.30` | s | `/scan` 数据断流看门狗超时时间 | 
| `vel_timeout` | `0.25` | s | `/feedback_vel` 数据断流看门狗超时时间 | 
| `stall_timeout` | `0.50` | s | 正常运行中电机堵转/卡死判定时间 | 

## 4. 模块详细算法设计

### 4.1 感知、中心线垂直距离解算与诊断指标输出

1. **静态外参变换与 ROI 裁剪：**

   * 过滤 `NaN`、`Inf` 及超出 `[range_min, range_max]` 的激光点。

   * 利用 `(laser_x_offset, laser_y_offset, laser_yaw_offset)` 将全视场有效点云投影至 `base_link` 坐标系 $(x_b, y_b)$。

   * 裁剪保留 $x_b \in [\text{roi\_x\_min}, \text{roi\_x\_max}]$ 且 $|y_b| \le \frac{W}{2} + \text{roi\_y\_margin}$ 的点云用于垄边拟合（**注意：全视场点云** $(x_b, y_b)$ **需保留用于后向障碍物与旋转扫掠圆盘安全检查**）。

2. **双边直线拟合与中心线有符号垂直距离** $d_C$ **解算：**

   * 按 $y_b > \text{lr\_split\_deadzone}$ 与 $y_b < -\text{lr\_split\_deadzone}$ 分离左右点集，分别运行 RANSAC 拟合左右垄边直线（内点集再做一次最小二乘精拟合），过滤 $|\arctan(k)| > \text{max\_line\_angle\_deg}$ 的直线：
     

     $$
     y_L = k_L x + b_L, \quad y_R = k_R x + b_R
     $$

   * **正常双边模式**（左右内点数均 $\ge \text{ransac\_min\_inliers}$ 且夹角差 $\Delta\theta_{\text{lr}} = |\theta_L - \theta_R| \le \text{parallel\_angle\_tol\_deg}$）：

     * 计算中心线平均航向角与等效中心线方程 $y_C = k_C x + b_C$：
       

       $$
       e_{\theta,\text{raw}} = \frac{\theta_L + \theta_R}{2}, \quad k_C = \tan(e_{\theta,\text{raw}}), \quad b_C = \frac{b_L + b_R}{2}
       $$

     * **计算机器人原点到中心线的有符号垂直距离** $d_C$（向左偏移为正）：
       

       $$
       d_{C,\text{raw}} = \frac{b_C}{\sqrt{1 + k_C^2}} = b_C \cos(e_{\theta,\text{raw}})
       $$

     * **计算左右垄边到机器人原点的法向距离与实测通道净宽：**
       

       $$
       d_L = \frac{b_L}{\sqrt{1 + k_L^2}}, \quad d_R = \frac{b_R}{\sqrt{1 + k_R^2}}, \quad W_{\text{meas}} = d_L - d_R
       $$

   * **单侧缺株降级模式**（仅单侧有效，或双边不平行时取内点数更多且残差更小的一侧）：
     基于有效侧的法向距离直接向垄道内侧平移半个标称垄宽 $W/2$：
     

     $$
     e_{\theta,\text{raw}} = \theta_{\text{valid}}, \quad d_{C,\text{raw}} = \begin{cases} d_L - \frac{W}{2} & (\text{仅左侧有效}) \\ d_R + \frac{W}{2} & (\text{仅右侧有效}) \end{cases}
     $$

   * 对 $(d_{C,\text{raw}}, e_{\theta,\text{raw}})$ 施加指数滑动平均滤波（EMA）得到平稳的中心线垂直横向偏差 $d_{C,\text{row}}$ 与中心线偏角 $e_{\theta,\text{row}}$。

3. **感知诊断指标全量输出（`/row/observation`）：**
   为便于实车调试时快速定位中心线跳变原因，感知节点每帧必须同步输出以下完整观测字段：

   * 几何与状态：`left_valid`、`right_valid`、`centerline_valid`、`percep_code`（状态码）

   * 核心偏差量：`d_C`（有符号垂直距离 $d_{C,\text{row}}$，m）、`heading_error`（中心线偏角 $e_{\theta,\text{row}}$，rad）

   * 诊断调试指标：`left_inliers` / `right_inliers`（左右拟合内点数量）、`left_rmse` / `right_rmse`（左右拟合正交均方根残差，m）、`lr_angle_diff`（左右直线夹角 $|\theta_L - \theta_R|$，rad）、`corridor_width`（实测通道净宽 $W_{\text{meas}}$，m）、`confidence`（综合中心线置信度 $C \in [0.0, 1.0]$）

4. **六类感知异常处理规范（必须严格实现）：**

| 感知情况 | 判定条件 | 处理方式与输出 | 
| ----- | ----- | ----- | 
| **左右垄边均有效** | 左右内点数达标、双边平行且 $W_{\text{meas}} \in [\text{width\_min}, \text{width\_max}]$ | 正常计算中心线垂直距离 $d_C$、偏角与通道宽度，`speed_scale = 1.0` | 
| **左侧垄边短时丢失** | 左侧拟合失败或与右侧不平行（右侧内点数更多），右侧有效 | 以右侧法向距离内移 $W/2$ 并融合历史滤波值辅助推算，`speed_scale = degraded_speed_scale` | 
| **右侧垄边短时丢失** | 右侧拟合失败或与左侧不平行（左侧内点数更多），左侧有效 | 以左侧法向距离内移 $W/2$ 并融合历史滤波值辅助推算，`speed_scale = degraded_speed_scale` | 
| **左右垄边均丢失** | 左右两侧均无法拟合有效直线（如完全驶出垄道或两侧无植株） | 标记 `percep_ok = False`，切入 `SAFETY_STOP` **停止运动**并上报双边丢失 | 
| **通道宽度异常** | $W_{\text{meas}} < \text{width\_min}$ 或 $W_{\text{meas}} > \text{width\_max}$ | 标记 `percep_ok = False`，切入 `SAFETY_STOP` **停止运动并报告通道宽度异常** | 
| **感知置信度过低** | 综合内点率、残差与平行度算出的 $C < \text{conf\_stop\_thresh}$ 或 $< \text{conf\_slow\_thresh}$ | 低于 `conf_stop_thresh` 立即切入 `SAFETY_STOP` **停车**；处于警告区间则**降速** (`speed_scale = degraded_speed_scale`) | 

5. **全向近场安全包络实时统计（用于预检与运行期防撞）：**
   基于变换到 `base_link` 下的全视场点云 $(x_b, y_b)$（剔除车体自身轮廓内点 $|x_b| \le L_{\text{half}}$ 且 $|y_b| \le W_{\text{half}}$）：

   * **正前方走廊净距（**$d_{\text{front}}$**）：** 统计 $x_b > L_{\text{half}}$ 且 $|y_b| < W_{\text{half}} + 0.05\text{ m}$ 走廊内的最小 $(x_b - L_{\text{half}})$。

   * **正后方走廊净距（**$d_{\text{rear}}$**）：** 统计 $x_b < -L_{\text{half}}$ 且 $|y_b| < W_{\text{half}} + 0.05\text{ m}$ 走廊内的最小 $(|x_b| - L_{\text{half}})$（用于 $\Delta x < 0$ 倒退安全检测）。

   * **左右侧向净距（**$d_{\text{left\_clear}}, d_{\text{right\_clear}}$**）：** 统计车体纵向包络 $x_b \in [-(L_{\text{half}} + 0.05),\ L_{\text{half}} + 0.05]$ 内，车体左右边缘（$\pm W_{\text{half}}$）到最近激光点的净距离。

   * **旋转外接圆安全半径（**$R_{\text{rot}}$**）与最近点距离（**$d_{\text{rot\_min}}$**）：** 计算车体旋转时的最大扫掠外接圆半径 $R_{\text{rot}} = \sqrt{L_{\text{half}}^2 + W_{\text{half}}^2} + \text{rotation\_safety\_margin}$，统计全视场内所有激光点到机器人中心欧氏距离 $\sqrt{x_b^2 + y_b^2}$ 的最小值 $d_{\text{rot\_min}}$。

### 4.2 目标锁定与 `temp_odom` 位姿积分模型

#### 4.2.1 临时局部坐标系（`temp_odom`）建立与目标 1:1 锁存

1. **接收目标瞬间建系（**$t = t_0$**）：**
   通过 `GOAL_CHECK` 预检后，冻结 $t_0$ 时刻的机器人坐标系 `base_link(t_0)` 作为固定在地面上的局部参考坐标系 `temp_odom`，将机器人在 `temp_odom` 中的初始位姿重置为：
   

   $$
   x(t_0) = 0.0, \quad y(t_0) = 0.0, \quad \psi(t_0) = 0.0
   $$

2. **固定目标坐标直接锁存（忠实于接收时刻 `base_link(t_0)`）：**
   由于外部下发的 $(\Delta x, \Delta y, \Delta\psi)$ 本身就是基于接收时刻 `base_link(t_0)` 的目标位置与朝向，锁存到 `temp_odom` 时**不做任何额外旋转变换，直接 1:1 赋值保存**：
   

   $$
   x_G = \Delta x, \quad y_G = \Delta y, \quad \psi_G = \Delta\psi
   $$

   
   任务执行期间，$(x_G, y_G, \psi_G)$ 在 `temp_odom` 中保持绝对静止，不再随机器人自身移动或旋转而改变。

#### 4.2.2 基于 `/feedback_vel` 的航向旋转速度积分（含换轴有效速度过滤）

`/feedback_vel` 反馈的是当前车体坐标系 `base_link` 下的瞬时速度 $(v_x^{body}, v_y^{body}, \omega_z^{body})$（小于 `vel_deadband` 的零漂噪声分量先置零）。在位姿积分前，先执行**有效积分门控**：

* **积分门控规则：**

  * 在 `IDLE` 和 `SAFETY_STOP` 状态下冻结积分更新。

  * 在 `AXIS_SWITCH` 换轴期间，屏蔽机械切换完成前的无效反馈（即 $|v_{\text{target,act}}| < \text{axis\_switch\_move\_thresh}$ 或方向与目标指令相反时，本周期速度置零不积分）；**一旦检测到目标轴产生同向且** $|v_{\text{target,act}}| \ge \text{axis\_switch\_move\_thresh}$ **的可信实际速度，立即开启积分计入位移**，换轴确认成功后无缝沿用已累计的位姿，彻底消除确认延迟导致的位移漏算。

在每个有效积分周期 $\Delta t$ 内，按以下步骤更新机器人在 `temp_odom` 中的位姿：

1. **累计偏航角梯形积分：**
   

   $$
   \psi(t) = \psi(t-1) + k_{\text{slip},\text{yaw}} \cdot \frac{\omega_z^{body}(t) + \omega_z^{body}(t-1)}{2} \Delta t
   $$

2. **车体速度旋转投影至 `temp_odom`：**
   

   $$
   \begin{bmatrix} v_x^{temp}(t) \\ v_y^{temp}(t) \end{bmatrix} = \begin{bmatrix} \cos\psi(t) & -\sin\psi(t) \\ \sin\psi(t) & \cos\psi(t) \end{bmatrix} \begin{bmatrix} k_{\text{slip},x} \cdot v_x^{body}(t) \\ k_{\text{slip},y} \cdot v_y^{body}(t) \end{bmatrix}
   $$

3. **`temp_odom` 平面位置梯形积分：**
   

   $$
   x(t) = x(t-1) + \frac{v_x^{temp}(t) + v_x^{temp}(t-1)}{2} \Delta t, \quad y(t) = y(t-1) + \frac{v_y^{temp}(t) + v_y^{temp}(t-1)}{2} \Delta t
   $$

#### 4.2.3 投影计算当前 `base_link` 单轴剩余误差（关键步骤）

* **工程物理意义：** 底盘的 `linear.x`（前后进退）和 `linear.y`（左右横移）始终跟随车体当前朝向。当机器人第一步执行 `ALIGN_CENTERLINE` 原地转正对齐垄间中心线后，车身自身的 X 轴已顺着垄道延伸方向、Y 轴垂直于垄道方向。此时必须将固定在地面 `temp_odom` 上的剩余目标向量 $(x_G - x(t),\ y_G - y(t))$ 重新投影到**当前车头朝向**的 `base_link` 轴上，从而分解出“沿中心线法向还需横移多少（$e_y^{body}$）”以及“沿中心线切向还需直行多少（$e_x^{body}$）”。

* **标量计算公式（无需外部矩阵库，两行三角函数即可实现）：**
  

  $$
  \Delta x_{\text{temp}} = x_G - x(t), \quad \Delta y_{\text{temp}} = y_G - y(t)
  $$

  

  $$
  e_x^{body}(t) = \Delta x_{\text{temp}} \cos\psi(t) + \Delta y_{\text{temp}} \sin\psi(t)
  $$

  

  $$
  e_y^{body}(t) = -\Delta x_{\text{temp}} \sin\psi(t) + \Delta y_{\text{temp}} \cos\psi(t)
  $$

  

  $$
  e_\psi(t) = \text{normalize}(\psi_G - \psi(t))
  $$

### 4.3 目标全包络安全预检与单轴分时状态机

#### 4.3.1 运动前全包络安全预检（`GOAL_CHECK`）

收到 `/custom_goal` 后，在驱动任何电机前必须依次执行以下 **8 项全包络安全检查**，任一项不通过则直接拒绝执行并进入 `SAFETY_STOP`（上报具体拒绝原因）：

1. **坐标系与数值合法性检查：**

   * 校验 `header.frame_id` 去除首尾斜杠后必须严格为 `"base_link"`；

   * 校验 $\Delta x, \Delta y, \Delta\psi$ 均为有限实数（非 `NaN` / `Inf`）。

2. **零位移静止分流：**

   * 若 $|\Delta x| \le \text{x\_tol}$ 且 $|\Delta y| \le \text{y\_tol}$ 且 $|\Delta\psi| \le \text{yaw\_tol}$，直接输出全零 `/cmd_vel` 并结束任务，不进入任何运动或旋转状态。

3. **传感器与感知状态检查：**

   * `/scan` 与 `/feedback_vel` 均未超时；

   * 若包含平移动作（$|\Delta x| > \text{x\_tol}$ 或 $|\Delta y| > \text{y\_tol}$），必须满足 `percep_ok == True` 且 `row_valid == True`。

4. **单次行程上限检查：**

   * $|\Delta x| \le \text{max\_goal\_x}$ 且 $|\Delta y| \le \text{max\_goal\_y}$。

5. **正向纵向（**$\Delta x > \text{x\_tol}$**）走廊检查（在横移后的位姿评估）：**

   * 要求车体前方走廊净距 $d_{\text{front}} > \text{front\_stop\_dist}$；同时确认前方 $[\text{L\_half},\ \text{L\_half} + \min(\Delta x, \text{roi\_x\_max}) + \text{front\_stop\_dist}]$ 走廊内无阻挡。

   * 若同一目标还包含横移（$|\Delta y| > \text{y\_tol}$），由于控制器先执行纯 Y 横移再执行纯 X 直行，前进走廊必须按**完成横移后的车体位姿**评估：将障碍点相对新车体换算为 $(x_b,\ y_b - \Delta y)$ 后再检查。这样“当前正前方被挡、但横移到垄内后前方可通行”的目标不会被误拒。

6. **负向纵向（**$\Delta x < -\text{x\_tol}$**，倒退行驶）后向障碍物检查（在横移后的位姿评估）：**

   * 首先检查 `has_rear_scan == True`（若雷达视场未覆盖车体后方，直接拒绝执行倒退指令）；

   * 要求车体后方走廊净距 $d_{\text{rear}} > \text{rear\_stop\_dist}$，防止倒车撞击后方人员、农具箱或已通过的垂枝障碍。

   * 与正向检查一致，若目标同时包含横移，后向净距同样按横移后的位姿评估。

7. **横向移动（**$|\Delta y| > \text{y\_tol}$**）全扫掠矩形通道检查（非仅检查终点）：**

   * 横移是分轴执行顺序中的第一步，因此横移扫掠仍按**当前位姿**评估。

   * 不只检查终点剩余距离，而是直接扫描**车体从起点横移至终点的完整扫掠矩形包络区域**内是否存在任何雷达障碍点：

     * 纵向包络：$x_b \in [-(L_{\text{half}} + 0.05),\ L_{\text{half}} + 0.05]$；

     * 左移扫掠带（$\Delta y > \text{y\_tol}$）：$y_b \in [W_{\text{half}},\ W_{\text{half}} + \Delta y + \text{side\_stop\_dist}]$；

     * 右移扫掠带（$\Delta y < -\text{y\_tol}$）：$y_b \in [-(W_{\text{half}} + |\Delta y| + \text{side\_stop\_dist}),\ -W_{\text{half}}]$。

   * 只要上述整个扫掠矩形区域内存在任何激光点，即判定横移路径中途会刮蹭蓝莓枝叶或碰撞障碍，直接拒绝目标。也就是说：横移本身必须可行，且横移后的前进/后退走廊也必须可行，目标才会通过预检。

8. **原地旋转与非居中偏心旋转扫掠圆盘检查（CRITICAL）：**

   * 当机器人需要执行任意旋转动作时——包括**纯原地旋转**（$|\Delta\psi| > \text{yaw\_tol}$）或**含平移动作前的中心线航向对齐**（$|e_{\theta,\text{row}}| > \text{yaw\_tol}$）：

   * **点云扫掠圆盘检查：** 检查全视场内最近点距离是否满足 $d_{\text{rot\_min}} > R_{\text{rot}}$（其中 $R_{\text{rot}} = \sqrt{L_{\text{half}}^2 + W_{\text{half}}^2} + \text{rotation\_safety\_margin}$ 为车体四角旋转扫掠外接圆安全半径）。若不满足，说明机器人当前**偏离垄中心过近（贴近一侧蓝莓植株）**，旋转时车身四角会扫进树丛，直接拒绝执行。

   * **垄壁几何裕量双重校核：** 当中心线感知有效时，额外校核机器人当前到左右垄壁的法向距离是否同时满足 $|d_L| > R_{\text{rot}}$ 且 $|d_R| > R_{\text{rot}}$，确保当前非居中位置具备足够旋转回转空间。

预检全部通过后，完成 `temp_odom` 目标 1:1 锁存并按以下规则分流启动（启动任何运动轴前均经过 `AXIS_SWITCH`）：

* **纯原地旋转任务**（无平移，仅 $|\Delta\psi| > \text{yaw\_tol}$）：$\rightarrow$ `AXIS_SWITCH(Z)` $\rightarrow$ `FINAL_YAW`。

* **含平移动作任务**（$|\Delta x| > \text{x\_tol}$ 或 $|\Delta y| > \text{y\_tol}$）：

  * 若 $|e_{\theta,\text{row}}| > \text{yaw\_tol}$：$\rightarrow$ `AXIS_SWITCH(Z)` $\rightarrow$ `ALIGN_CENTERLINE` $\rightarrow$ `AXIS_SWITCH(Y)` $\rightarrow$ `SHIFT_Y` $\rightarrow$ `AXIS_SWITCH(X)` $\rightarrow$ `MOVE_X` $\rightarrow$ （若 $|e_\psi| > \text{yaw\_tol}$）`AXIS_SWITCH(Z)` $\rightarrow$ `FINAL_YAW`。

  * 若 $|e_{\theta,\text{row}}| \le \text{yaw\_tol}$：跳过 `ALIGN_CENTERLINE`，按 `Y → X → FINAL_YAW` 顺序逐轴切换执行。

#### 4.3.2 主动切轴确认状态（`AXIS_SWITCH`）设计

* **进入条件：** 任务启动或上一轴达到到位容差，需要启动新的运动轴 `target_axis`（`X`、`Y` 或 `Z`）时进入。

* **执行动作：** 直接按目标轴误差方向下发最小启动速度 $\text{sign}(\text{error}) \cdot v_{\min}$（其余两轴严格为 `0.0`），主动触发底盘换轴机构动作。

* **实时积分与确认判据：**

  * 机械切换完成前（目标轴实际速度低于 `axis_switch_move_thresh` 或方向不符），屏蔽反馈速度，不扣减目标距离；

  * 一旦检测到目标轴产生同向且 $|v_{\text{target,act}}| \ge \text{axis\_switch\_move\_thresh}$ 的可信实际速度，**立即开始按第 4.2.2 节公式将位移计入 `temp_odom` 积分**；

  * 当连续 `axis_switch_confirm_frames` 帧满足上述阈值条件时，判定换轴确认成功，正式进入对应运动控制状态并**继续沿用已累计的位移**（若换轴确认期间目标剩余误差已提前进入到位容差，则直接结束当前轴并触发下一轴或完成任务）。

* **超时保护：** 若超过 `axis_switch_timeout` 仍未完成换轴确认，立即切入 `SAFETY_STOP` 停车并上报换轴超时故障。

#### 4.3.3 各运动轴闭环控制律

* **`ALIGN_CENTERLINE`（Z 轴对齐中心线）：**
  以实时滤波后的雷达中心线偏角 $e_{\theta,\text{row}}$ 为误差，采用 PD 阻尼控制：
  

  $$
  \omega_{\text{raw}} = K_{p\theta} \cdot e_{\theta,\text{row}} - K_{d\theta} \cdot \omega_{z,\text{act}}
  $$

  
  当 $|e_{\theta,\text{row}}| \le \text{yaw\_tol}$ 时结束对齐，直接发起下一轴的 `AXIS_SWITCH`。

* **`SHIFT_Y`（Y 轴横移）：**
  以第 4.2.3 节投影计算出的当前车体横向误差 $e_y^{body}(t)$ 为控制输入（$v_{y,\text{raw}} = K_{py} \cdot e_y^{body}(t)$），到达 `y_tol` 后发起下一轴 `AXIS_SWITCH`；同时监测目标移动侧的枝叶净距，若小于 `side_stop_dist` 立即触发 `SAFETY_STOP`。

* **`MOVE_X`（X 轴沿中心线直行或倒退）：**

  1. 以第 4.2.3 节投影计算出的当前车体纵向误差 $e_x^{body}(t)$ 为控制输入，并按终点制动曲线限速：

     $$
     v_{\text{brake}} = \sqrt{2\,a_{\text{decel}}\max(|e_x^{body}|-x_{\text{tol}},0)},\qquad
     v_{\text{cmd}} = \operatorname{sign}(e_x^{body})\min(v_{x,\max},\,K_{px}|e_x^{body}|,\,v_{\text{brake}})
     $$

     其中 $a_{\text{decel}}$ 为 `decel_x`。远离目标时仍可保留 `vx_min`；进入制动区（$v_{\text{cmd}} < v_{x,\min}$）后取消最小速度限幅，使速度连续降到零。最终指令再经变化率限制 $|v_{\text{cmd},k}-v_{\text{cmd},k-1}| \le a_{\max}\Delta t$（`acc_limit`）。到达 `x_tol` 后发起下一轴 `AXIS_SWITCH` 或完成任务。

     **停车误差验证：** 轴序列耗尽后不立即把最后一条指令置零，而是在 `SETTLING` 内按同一 $a_{\max}=\text{acc\_limit}$ 限速把指令连续降到零（避免终点速度台阶）。直到零速指令真正发出时才锁存 `temp_odom` 位姿与误差；确认停稳后记录这段时间内由反馈速度积分得到的实际移动距离 `stop_travel`，写入 `/navigation/state` 的 telemetry。仿真验收 runner 另用真值 TF 在零速指令时刻记录位姿，在 `GOAL_REACHED` 时计算真实滑行距离 `stop_travel_truth`（并与 telemetry 对照），写进用例结果 JSON；TC-02 额外要求 `stop_travel_truth < 0.05 m`。这些数据用于标定 `decel_x` / `acc_limit` 与评估停车过冲。

  2. **中途偏航重对齐插队：** 若直行过程中 $|e_{\theta,\text{row}}| > \text{realign\_yaw\_thresh}$ 且剩余 $|e_x^{body}(t)| > 0.25\text{ m}$，暂停直行并直接切入 `AXIS_SWITCH(Z)` $\rightarrow$ `ALIGN_CENTERLINE`，重新对齐中心线方向后再切回 `AXIS_SWITCH(X)` $\rightarrow$ `MOVE_X` 继续推进。

  3. **双向走廊防撞保护：** 前进（$e_x^{body} > 0$）时监控 $d_{\text{front}}$，低于 `front_stop_dist` 立即输出全零暂停，处于 `front_stop_dist ~ front_slow_dist` 之间线性降速；倒退（$e_x^{body} < 0$）时同理监控 $d_{\text{rear}}$ 与 `rear_stop_dist` / `rear_slow_dist`。

  4. **过冲驶出垄壁保护：** 若因目标距离设置过长导致车体完全驶出蓝莓垄、两侧垄壁同时丢失，由顶部安全看门狗中的 `BOTH_LOST` 判定立即触发 `SAFETY_STOP` 停车。

* **`FINAL_YAW`（Z 轴附加偏航旋转）：**
  以 `temp_odom` 下的偏航误差 $e_\psi(t) = \text{normalize}(\psi_G - \psi(t))$ 为控制输入，到达 `yaw_tol` 后输出全零速度并完成任务；运行期间持续监控旋转外接圆最近点距离 $d_{\text{rot\_min}}$，若小于 $R_{\text{rot}}$ 立即触发 `SAFETY_STOP`。

## 5. 独立安全看门狗与异常处理优先级

控制循环（建议 `20 Hz`）最顶部必须优先执行以下安全检查，任一触发均无条件切入 `SAFETY_STOP` 并下发全零 `/cmd_vel`：

1. **传感器与反馈断流看门狗：** `/scan` 超时（`> scan_timeout`）或 `/feedback_vel` 超时（`> vel_timeout`）。

2. **感知严重异常急停：** 处于 `ALIGN_CENTERLINE`、`SHIFT_Y` 或 `MOVE_X` 阶段时，`percep_ok` 变为 `False`（双边丢失 `BOTH_LOST`、通道宽度异常 `WIDTH_ABNORMAL` 或置信度跌破停车阈值）。

3. **换轴超时故障：** 在 `AXIS_SWITCH` 阶段等待时间超过 `axis_switch_timeout` 仍未完成换轴确认。

4. **运行期堵转/卡死检测：** 在正常运动阶段（非障碍物暂停状态），连续 `stall_timeout` 时间下发有效速度指令（$\ge 0.05$）但对应轴实际反馈速度仍小于 `0.01`。

## 6. 验收测试清单（Acceptance Criteria）

1. **真实 `/scan` 数据回放与 RANSAC 参数标定：** 录制蓝莓园实景 `/scan` 数据包（包含正常行间、单侧缺株、垂枝探出场景），标定 `ransac_iters`、`ransac_dist_thresh`、`ransac_min_inliers` 与 `max_fit_rmse`；验证 `/row/observation` 输出的垂直距离 $d_C$、内点数、残差、双边夹角与置信度无异常跳变。

2. **消息语义与全包络 `GOAL_CHECK` 拒绝测试：**

   * 下发 `frame_id != "base_link"` 的目标，验证节点直接拒绝并报错；

   * 下发含障碍物的远距离横移目标（终点空旷但路径中间有障碍），验证全扫掠矩形检测能提前拦截并拒绝；

   * 下发倒退指令（$\Delta x < 0$），在无后视雷达或后方有障碍物时验证预检拒绝；

   * 将机器人刻意贴近一侧蓝莓垄壁停放后下发旋转指令，验证旋转外接圆半径 $R_{\text{rot}}$ 检查能提前拦截防碰。

3. **异常分级与零指令验收：** 遮挡单侧雷达模拟缺株时降速 50%，遮挡双侧或宽度异常时急停；斜停下发 `(0.0, 0.0, 0.0)` 时三轴严格输出 `0.0` 保持静止。

4. **`temp_odom` 旋转锁定与积分验收：** 下发包含旋转与平移的组合指令（如 `(2.0, 0.2, 1.57)`），验证目标仅在接收时刻解释一次并 1:1 锁定在 `temp_odom`，旋转后投影到当前 `base_link` 的剩余 X/Y 误差坐标轴不混淆。

5. **主动切轴确认与组合全流程验收：** 下发 `(3.0, 0.15, 0.0)`，验证 `AXIS_SWITCH` 下发新轴速度触发换轴、检测到可信实际速度即刻积分、以及“对齐中心线 $\rightarrow$ 垂直中心线横移 $\rightarrow$ 沿中心线直行（含中途重对齐） $\rightarrow$ 停车”全流程。