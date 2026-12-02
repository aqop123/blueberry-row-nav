# 蓝莓果园单垄导航 Gazebo 仿真测试环境搭建与集成方案（Ridgeback + virtual_maize_field）

## 1. 仿真系统架构与设计原则

本方案旨在 ROS 2 Humble + Gazebo 环境中构建一套高保真、闭环可复现的仿真测试平台，用于验证《蓝莓果园单垄无图自主导航系统开发规格书》（`blueberry_row_nav_spec.md`）中的感知、预检与单轴分时控制逻辑。

### 1.1 系统数据流拓扑

```
┌─────────────────────────────────────────────────────────────────────────┐
│ Gazebo 仿真世界 (FieldRobotEvent/virtual_maize_field)                   │
│  • 平坦地面 + 固定行距作物行 + 可配置单/双侧缺株 + 局部障碍物           │
└────────────────────────────────────┬────────────────────────────────────┘
                                     │ (物理碰撞与激光射线检测)
┌────────────────────────────────────▼────────────────────────────────────┐
│ 全向机器人平台 (ros-humble-clearpath-simulator / Ridgeback)              │
│  • 麦克纳姆轮全向驱动插件 (接收速度指令，输出底层物理运动)               │
│  • 2D 激光雷达传感器 (输出原始 LaserScan)                               │
│  • 底层里程计插件 (输出包含位姿与车体瞬时速度的 Odometry)               │
└──────────────┬─────────────────────────────────────┬────────────────────┘
               │ (原始 Scan 话题重映射)              │ (仅提取 twist 速度分量)
               ▼                                     ▼
        [ /scan 话题 ]                 ┌──────────────────────────────┐
               │                       │ 实际速度反馈桥接节点         │
               │                       │ (剥离 Pose，可选注入噪声/延迟)│
               │                       └──────────────┬───────────────┘
               │                                      ▼
               │                             [ /feedback_vel ]
               │                                      │
               └──────────────────┬───────────────────┘
                                  ▼
┌─────────────────────────────────────────────────────────────────────────┐
│ 待测核心节点 (single_axis_omni_row_navigator)                           │
│  • 严格遵循无图、无外部 /odom 位姿输入约束                              │
│  • 发布单轴互斥 /cmd_vel、/navigation/state 及 /row/observation         │
└─────────────────────────────────────────────────────────────────────────┘
```

### 1.2 核心仿真隔离原则
* **彻底屏蔽外部位姿真值：** 导航节点严禁订阅仿真器发布的 `/odom` 或 `/tf` 中的全局/里程计位姿；仿真真值仅用于测试脚本在事后评估最终停靠精度误差。
* **尺寸与参数同源对齐：** Clearpath Ridgeback 属于中型全向底盘（机身长约 `0.96 m`、宽约 `0.79 m`），开发 Agent 在配置仿真环境时，必须同步更新导航节点的车体尺寸参数与雷达安装外参，确保扫掠防撞与侧向净距计算准确。

---

## 2. 环境依赖安装与工程目录结构

### 2.1 软件包安装要求
开发 Agent 需在 Ubuntu 22.04 + ROS 2 Humble 环境下准备以下组件：
1. **Clearpath 仿真器套件：** 通过系统包管理器安装 `ros-humble-clearpath-simulator` 及配套的 `ros-humble-clearpath-config`、`ros-humble-clearpath-desktop`（提供 Ridgeback URDF 模型、Gazebo 全向运动插件及 RViz 可视化配置）。
2. **农田行间场景生成器：** 优先通过 `ros-humble-virtual-maize-field` 二进制包安装；若源中版本过旧，则克隆 `FieldRobotEvent/virtual_maize_field` 官方仓库（对应 ROS 2 Humble 分支）至工作空间并执行 `colcon build` 编译。

### 2.2 仿真集成功能包目录规划
在现有工作空间 `src/` 下新建独立仿真启动与桥接功能包 `blueberry_sim_bringup`，结构如下：

* **`blueberry_sim_bringup/config/`**
  * `clearpath_ridgeback.yaml`：定义 Ridgeback 底盘驱动类型及前向/顶置 2D 激光雷达传感器配置。
  * `field_generation.yaml`：定义 `virtual_maize_field` 蓝莓垄道环境生成参数。
  * `sim_nav_params.yaml`：适配 Ridgeback 物理尺寸与雷达外参的导航节点参数覆盖文件。
  * `sim_rviz.rviz`：预加载机器人模型、雷达点云、拟合垄边线段与中心线箭头的 RViz 视图配置。
* **`blueberry_sim_bringup/worlds/`**
  * 存放由生成器预生成的 `.world` 静态场景文件及对应的作物真值标注文件，避免每次启动重新生成耗时。
* **`blueberry_sim_bringup/scripts/`**
  * `feedback_vel_bridge`：实际速度反馈剥离与故障注入桥接节点。
  * `sim_test_runner`：自动化验收用例下发与真值误差统计脚本。
* **`blueberry_sim_bringup/launch/`**
  * `sim_row_nav.launch.py`：一键拉起 Gazebo 场景、Ridgeback 机器人、话题桥接、导航核心节点与 RViz 的主启动文件。

---

## 3. `virtual_maize_field` 蓝莓垄道场景定制

开发 Agent 需调用 `virtual_maize_field` 的世界生成工具，按以下参数生成贴合蓝莓园特征的仿真世界：

| 配置维度 | 推荐仿真参数设置 | 工程目的与验证目标 |
| :--- | :--- | :--- |
| **地面起伏度** | 设为完全平坦（高度起伏振幅为 `0.0 m`） | 还原蓝莓园平地前提，排除 2D 雷达俯仰扫地噪点干扰 |
| **作物行数量与长度** | 生成 `4` 行、单行长度 `15.0 m` | 提供充足的纵向直行测试空间，同时保留相邻垄以验证 ROI 隔离能力 |
| **行间距（`row_width`）** | 默认设为 `1.60 m` ~ `1.80 m`（或按实车比例缩放） | Ridgeback 车宽约 `0.79 m`，`1.70 m` 行距可留出充足的左右横移空间（`±0.25 m`）以测试 `SHIFT_Y` 与偏心旋转预检 |
| **单行分段设计** | 前 `6 m` 密集种植 $\rightarrow$ 中段 `2 m` 单侧缺株 $\rightarrow$ 后段恢复正常 $\rightarrow$ 末端开阔区 | 单次巡航即可完整覆盖 `BOTH_VALID`、`RIGHT_LOST_DEGRADED`（降速 50%）以及驶出垄尾的 `BOTH_LOST` 急停 |
| **行间杂草密度** | 设置低密度随机小杂草（高度低于雷达扫描面或零星点） | 验证 RANSAC 内点容差与 `lr_split_deadzone` 对中线零星干扰点的过滤效果 |

---

## 4. Ridgeback 平台配置与接口适配规范

### 4.1 传感器与底盘配置
通过 Clearpath 的标准配置机制（`robot.yaml`）声明仿真机器人硬件组合：
* **底盘平台型号：** 选用 `r100`（Clearpath Ridgeback 全向平台），确保底盘在 Gazebo 中加载全向平面运动控制器，支持 `linear.x`、`linear.y` 与 `angular.z` 三自由度速度响应。
* **2D 激光雷达配置：** 在车身前部或顶部中心安装一台单线 2D 激光雷达（如 `hokuyo_ust` 或 `sick_tim`），扫描频率设为 `20 Hz` ~ `40 Hz`，水平视场角不小于 `270°`，安装高度需确保激光平面稳定切过作物灌木中部主枝干。

### 4.2 物理外参同步映射表
开发 Agent 必须查阅生成的 Ridgeback URDF 物理参数，将以下真实尺寸填入 `sim_nav_params.yaml`，严禁沿用默认小车参数：

| 导航节点参数名 | Ridgeback 仿真对应值 | 说明 |
| :--- | :--- | :--- |
| `robot_half_width` | `0.40 m` | Ridgeback 车体半宽（含护栏外廓约 `0.79 m / 2`） |
| `robot_half_length` | `0.48 m` | Ridgeback 车体半长（约 `0.96 m / 2`） |
| `rotation_safety_margin` | `0.08 m` | 原地旋转外接圆安全裕量（此时旋转安全半径 $R_{\text{rot}} \approx 0.70\text{ m}$） |
| `laser_x_offset` | 按 URDF 实际前向安装偏置填写 | 若雷达装在车头正上方（如 `+0.39 m`），必须精确补偿至 `base_link` |
| `laser_y_offset` | `0.0 m` | 雷达横向居中安装 |
| `laser_yaw_offset` | `0.0 rad` | 雷达正前方与车头 X 轴对齐 |

### 4.3 话题与坐标系重映射规则
Clearpath ROS 2 仿真默认带有机器人命名空间（如 `/r100_0000/...`），开发 Agent 需在 Launch 文件中配置重映射或话题转发：
* **激光雷达输入：** 将 Ridgeback 发布的 2D 雷达话题（如 `/r100_0000/sensors/lidar2d_0/scan`）重映射至标准 `/scan`。
* **速度指令输出：** 将导航节点发布的 `/cmd_vel` 重映射至 Ridgeback 的底盘速度接收话题（如 `/r100_0000/cmd_vel`）。
* **TF 坐标系一致性：** 确保 `/scan` 消息头中的 `frame_id` 与导航节点外参变换逻辑一致（若雷达自带独立 `lidar2d_0_laser` 坐标系，可通过上述 `laser_*_offset` 参数在节点内部完成静态刚体变换，无需额外依赖外部 TF 树）。

---

## 5. 实际速度反馈桥接节点规格（`feedback_vel_bridge`）

为在 Gazebo 中严格模拟“无外部里程计、仅提供底盘三轴实际速度反馈”的硬件条件，开发 Agent 需编写一个轻量化适配节点，满足以下功能要求：

1. **纯速度提取与位姿剥离：**
   * 订阅 Ridgeback 的底层里程计话题（如 `/r100_0000/platform/odom`）。
   * 仅读取消息中的 `twist.twist`（车体局部坐标系下的瞬时线速度 `linear.x`、`linear.y` 与角速度 `angular.z`），**彻底丢弃 `pose.pose` 字段**，以 `geometry_msgs/msg/Twist` 格式发布至 `/feedback_vel`。
2. **可选物理延迟与噪声注入（参数化开关）：**
   * 提供 `vel_noise_std` 参数（默认 `0.005`）：在反馈速度上叠加零均值高斯白噪声，测试积分漂移与死区滤波鲁棒性。
   * 提供 `vel_delay_ms` 参数（默认 `40 ms`）：通过环形队列模拟真实 CAN 总线与电机驱动器的速度反馈延迟，验证 `AXIS_SWITCH` 主动切轴确认机制的时序稳定性。
3. **测试故障注入服务/话题（用于看门狗验收）：**
   * 提供 `/sim/drop_feedback` 与 `/sim/drop_scan` 布尔开关：触发后停止转发对应话题，用于自动化验证导航节点的双路数据断流看门狗；提供 `/sim/simulate_stall` 开关：触发后将 `/feedback_vel` 强制置零，用于验证电机堵转急停保护。

---

## 6. 一键仿真启动编排（`sim_row_nav.launch.py`）

开发 Agent 实现的 Launch 文件应按以下逻辑顺序编排各组件：
1. **启动 Gazebo 服务端与客户端：** 加载预生成的 `virtual_maize_field` 蓝莓垄道 `.world` 文件，启用仿真时间 `use_sim_time:=true`。
2. **生成 Ridgeback 机器人实例：** 支持通过 Launch 参数 `spawn_x`、`spawn_y`、`spawn_yaw` 指定机器人初始在垄道内的位置与偏航角（便于一键复现“居中正对”、“斜停 `15°`”或“偏心靠右停放”等初始工况）。
3. **启动桥接与适配节点：** 启动 `feedback_vel_bridge` 节点及 `/scan`、`/cmd_vel` 话题重映射。
4. **启动待测导航节点：** 加载 `sim_nav_params.yaml` 并启动 `single_axis_omni_row_navigator`，确保全节点统一使用仿真时钟。
5. **启动可视化监控：** 启动 RViz2 加载 `sim_rviz.rviz`，实时显示垄边拟合线、中心线箭头，同时在终端打印 `/navigation/state` 与 `/row/observation` 诊断状态。

---

## 7. 仿真阶段验收测试用例清单

开发 Agent 完成环境搭建后，必须依次运行以下 6 项仿真测试用例并记录结果（所有位姿误差均通过对比 Gazebo 实体真值位姿得出）：

| 用例编号 | 测试场景与初始姿态 | 下发 `/custom_goal` 指令 | 预期行为与验收通过标准 |
| :--- | :--- | :--- | :--- |
| **TC-01** | 零位移静止测试（车体斜停 `12°` 于垄内） | `(0.0, 0.0, 0.0)` | 节点直接上报完成，`/cmd_vel` 三轴输出全程严格为 `0.0`，车体纹丝不动 |
| **TC-02** | 斜停组合位移与 `temp_odom` 闭环精度测试（车体斜停 `12°`） | `(3.0, 0.15, 0.0)` | 1. 先纯 Z 轴对齐中心线；2. 下发 Y 轴速度触发 `AXIS_SWITCH` 并实时积分，左移至对应位置；3. 沿中心线直行；4. 最终在 `temp_odom` 下的真实物理停靠误差 `< 0.05 m` |
| **TC-03** | 纯原地旋转与非居中防碰预检测试（车体偏心靠右 `0.25 m` 停放） | `(0.0, 0.0, 1.57)` | `GOAL_CHECK` 计算出外接旋转圆盘将侵入右侧灌木丛，在原地直接拒绝执行并上报净空不足 |
| **TC-04** | 横移全扫掠矩形防撞预检测试（左侧前方 `0.30 m` 处存在凸出枝条） | `(2.0, 0.25, 0.0)` | `GOAL_CHECK` 在扫掠矩形包络内检测到侵入点云，直接拦截并拒绝起步 |
| **TC-05** | 单侧缺株降级与驶出垄尾急停测试（车体居中正对） | `(12.0, 0.0, 0.0)` | 经过中段缺株区时自动切换为 `RIGHT_LOST_DEGRADED` 且线速度降至 `50%`；驶出垄道尽头进入开阔区时触发 `BOTH_LOST` 并立即进入 `SAFETY_STOP` |
| **TC-06** | 数据断流与电机堵转看门狗测试（直行运动过程中） | 触发 `/sim/drop_scan` 或 `/sim/simulate_stall` | 节点在 `scan_timeout`（`0.30 s`）或 `stall_timeout`（`0.50 s`）内强制切断 `/cmd_vel` 输出全零，状态锁定为 `SAFETY_STOP` |