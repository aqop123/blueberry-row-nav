# ROS 2 Humble 双 2D LiDAR 外参标定与点云融合系统开发任务书

## 1. 项目背景

需要开发一套基于 ROS 2 Humble 的双 2D 激光雷达数据融合系统。

机器人上安装了两个 2D LiDAR，两个雷达安装在不同位置，扫描平面基本一致。

系统需要分别订阅两个雷达发布的 LaserScan 数据，通过外参标定、数据预处理、时间同步、坐标变换和点云融合，最终生成一帧统一坐标系下的 PointCloud2 数据，供后续环境感知模块使用。

本项目采用 C++ 开发，使用 ROS 2 TF2、laser_geometry、message_filters 和 PCL 等技术。

## 2. 项目目标

### 2.1 核心目标

实现以下功能：

1. 支持两个 2D LiDAR 的 LaserScan 数据输入。
2. 支持双雷达相对外参标定。
3. 支持将两个雷达的坐标系统一到机器人 base_link。
4. 支持双雷达数据时间同步。
5. 支持 LaserScan 转 PointCloud2。
6. 支持无效数据过滤。
7. 支持 TF 坐标变换。
8. 支持两个点云合并。
9. 支持融合点云发布。
10. 支持 RViz2 可视化和融合质量验证。

### 2.2 已确定的项目条件

| 项目 | 条件 |
|---|---|
| 操作系统 | Ubuntu 22.04 |
| ROS 版本 | ROS 2 Humble |
| 开发语言 | C++ |
| 雷达数量 | 2 个 |
| 雷达类型 | 2D LiDAR |
| 安装方式 | 不同安装位置 |
| 扫描平面 | 基本一致 |
| 输入数据 | sensor_msgs/msg/LaserScan |
| 输出数据 | sensor_msgs/msg/PointCloud2 |
| 输出坐标系 | base_link |
| 使用场景 | 环境感知 |

注意：目前两个雷达的具体型号、安装方向、Topic 名称、实际外参和扫描频率尚未确定。

不得在代码中假设这些数据已经确定。所有相关参数必须支持配置。

## 3. 系统总体架构

系统按照以下数据处理流程实现：

    LiDAR 1                  LiDAR 2
       |                        |
    /lidar1/scan             /lidar2/scan
       |                        |
       +-----------+------------+
                   |
                   v
            数据预处理模块
                   |
                   v
              时间同步模块
                   |
                   v
           LaserScan 数据投影
                   |
                   v
           PointCloud2 数据
                   |
                   v
             TF 坐标变换
                   |
             +-----+-----+
             |           |
             v           v
         cloud1_base  cloud2_base
             |           |
             +-----+-----+
                   |
                   v
              点云融合模块
                   |
                   v
              点云滤波模块
                   |
                   v
           /lidar/points_fused
                   |
                   v
                RViz2

统一参考坐标系：

    base_link

两个雷达的坐标系：

    lidar1_link
    lidar2_link

TF 树：

    base_link
      ├── lidar1_link
      └── lidar2_link

## 4. 功能模块要求

### 4.1 模块一：外参标定

外参标定是本项目的首要任务。

需要求解两个雷达之间的相对变换关系。

采用二维平面变换模型：

    T = [ R  t ]
        [ 0  1 ]

其中：

    R = [ cos(theta)  -sin(theta) ]
        [ sin(theta)   cos(theta) ]

    t = [ tx ]
        [ ty ]

需要求解：

    tx
    ty
    theta

如果两个雷达存在不可忽略的高度差、Roll 或 Pitch，应支持完整三维变换，而不能强制采用纯二维模型。

#### 4.1.1 标定方法

优先实现基于公共环境特征的二维外参标定方法。

建议采用：

- 多墙面约束。
- 点到线距离误差。
- 最近邻对应点搜索。
- 鲁棒损失函数。
- 非线性最小二乘优化。

优化目标：

    min Σ ρ(n_i^T(Rp_i + t - q_i))

其中：

- p_i：雷达 1 中的点。
- q_i：雷达 2 中的对应点。
- n_i：参考线法向量。
- R：旋转矩阵。
- t：平移向量。
- ρ：鲁棒损失函数。

允许使用 Ceres Solver 或其他适合的优化库。

也可以实现 ICP 作为辅助配准或初值估计方法，但必须处理错误匹配和局部最优问题。

#### 4.1.2 标定数据采集

提供独立的标定数据采集功能。

支持：

- 订阅两个 LaserScan。
- 保存同步的标定数据。
- 记录时间戳。
- 过滤无效距离。
- 支持 ROS 2 Bag 数据回放。

建议同时支持多帧数据联合标定，而不是只使用单帧扫描。

#### 4.1.3 标定可观测性

不能只依赖单一方向的一面墙来求解全部外参。

单一平面可能导致沿墙方向的平移不可观测或约束不足。

应尽可能采集：

- 不同方向的墙面。
- 墙角。
- 多个非平行平面。
- 多个不同观测位置的数据。

优化过程中需要检查退化情况，并输出标定质量指标。

#### 4.1.4 标定结果输出

标定程序需要输出：

- tx
- ty
- theta
- RMSE
- 有效匹配点数量
- 优化是否收敛
- 标定质量提示

保存结果为 YAML 文件。

注意：

两个雷达之间的相对外参不等于两个雷达到 base_link 的全部外参。

如果需要得到：

    T_base_lidar1
    T_base_lidar2

必须明确其中一个雷达到 base_link 的安装位姿，或者通过已知的机器人参考坐标系进行联合标定。

不得仅凭两个雷达之间的相对外参，虚构两个雷达相对于 base_link 的绝对安装位姿。

### 4.2 模块二：TF 坐标系管理

使用 tf2_ros 管理坐标变换。

目标 TF：

    base_link
      ├── lidar1_link
      └── lidar2_link

要求：

1. 支持从 YAML 加载外参。
2. 支持通过静态 TF 发布外参。
3. 支持 TF 查询。
4. 检查坐标变换是否存在。
5. 检查变换方向是否正确。
6. 处理 TF 查询异常。
7. 不允许重复发布同一组 TF。

需要考虑机器人现有 TF 树，不能与底盘驱动已有的 TF 冲突。

如果已有节点发布雷达到 base_link 的 TF，应直接复用，不得重复发布。

### 4.3 模块三：LaserScan 数据预处理

分别处理两个雷达的输入数据。

输入：

    /lidar1/scan
    /lidar2/scan

消息类型：

    sensor_msgs/msg/LaserScan

预处理内容：

1. 检查消息是否为空。
2. 检查时间戳。
3. 检查 frame_id。
4. 检查角度范围。
5. 检查角度分辨率。
6. 检查量程范围。
7. 过滤 NaN。
8. 过滤 Inf。
9. 过滤超出有效量程的数据。
10. 可选距离阈值过滤。

有效点判断：

    isfinite(r) &&
    range_min <= r &&
    r <= range_max

要求：

- 不修改原始输入消息。
- 预处理参数支持 YAML 配置。
- 记录无效数据比例。
- 不得默认删除所有孤立点。
- 保留环境感知所需的细小障碍物信息。

### 4.4 模块四：时间同步

使用 ROS 2 message_filters。

同步策略：

    ApproximateTime< LaserScan, LaserScan >

初始配置：

    queue_size: 10
    max_sync_interval: 0.02

以上仅为初始测试参数，必须根据雷达实际频率、时间戳和运动误差进行调整。

要求：

1. 统计两个雷达的时间戳差。
2. 支持最大时间差配置。
3. 超出时间差阈值时丢弃本次匹配。
4. 记录同步成功次数。
5. 记录同步失败次数。
6. 记录平均时间差和最大时间差。
7. 处理时间戳异常和乱序消息。

注意：

ApproximateTime 只负责消息匹配，不代表硬件时间同步。

如果两个雷达使用不同的时钟基准，必须先处理时钟偏差问题。

### 4.5 模块五：LaserScan 转 PointCloud2

使用 laser_geometry。

主要接口：

    laser_geometry::LaserProjection

要求：

1. 两路 LaserScan 独立转换。
2. 保留有效点。
3. 正确处理 frame_id。
4. 保留对应消息时间信息。
5. 支持扫描时间信息检查。

输出：

    cloud1
    cloud2

优先使用 PointXYZ 或 PointXYZI。

如果原始数据不提供有效 intensity，不得伪造强度信息。

注意：

对于运动状态下的机器人，LaserScan 内部各束激光的采样时间并不完全相同。

第一版允许先实现静态环境下的基础投影，后续再增加逐束运动补偿。

### 4.6 模块六：TF 坐标变换

使用 tf2_ros 和 tf2_sensor_msgs。

将两路点云统一变换到：

    base_link

数学关系：

    P_base_1 = T_base_lidar1 * P_lidar1

    P_base_2 = T_base_lidar2 * P_lidar2

要求：

1. 按照消息时间戳查询 TF。
2. 正确处理坐标变换方向。
3. 处理 TF 不存在的情况。
4. 处理 TF 查询超时。
5. 不允许在变换失败时直接将原始点云当作 base_link 点云发布。
6. 确保输出点云坐标系正确。

建议使用 tf2_sensor_msgs 提供的 PointCloud2 变换能力。

### 4.7 模块七：点云融合

第一版采用直接合并策略。

数学表达：

    P_fused = P_base_1 ∪ P_base_2

使用 PCL：

    pcl::PointCloud<pcl::PointXYZ>

合并：

    *cloud_fused = *cloud1_base + *cloud2_base;

要求：

1. 合并前确认两份点云坐标系一致。
2. 检查空点云。
3. 检查点云尺寸。
4. 支持最大点数限制。
5. 避免不必要的数据拷贝。
6. 保持点云数据结构合法。

第一版不需要实现复杂的重叠区域融合算法。

后续可增加：

- VoxelGrid 降采样。
- 半径离群点过滤。
- 重复点处理。
- 区域筛选。

所有滤波功能应提供独立开关。

### 4.8 模块八：融合结果发布

输出话题：

    /lidar/points_fused

消息类型：

    sensor_msgs/msg/PointCloud2

输出坐标系：

    base_link

要求：

1. 输出 header.frame_id 正确。
2. 输出 header.stamp 与融合参考时刻一致。
3. 数据结构合法。
4. 输出频率可配置。
5. 支持 RViz2 显示。
6. 不发布空的无效结果，除非配置明确允许。

如果后续加入运动补偿，应明确融合参考时刻，不能直接使用未经处理的某一路原始时间戳。

## 5. 运动补偿设计

运动补偿属于第二阶段功能。

第一阶段先实现静态融合和基本动态测试。

第二阶段考虑：

1. 使用机器人 odom 数据。
2. 使用 IMU 或可靠的运动估计。
3. 利用 LaserScan 的 time_increment。
4. 计算每束激光的采样时刻。
5. 将不同时间的点变换到统一参考时刻。
6. 合并补偿后的点云。

运动补偿参考公式：

    P_ref =
        T_ref_odom
        * T_odom_base(t)
        * T_base_lidar
        * P_lidar(t)

前提是具备可靠的连续运动估计和对应时间段内的 TF 数据。

不得将 ApproximateTime 当成运动补偿的替代方案。

## 6. 工程目录结构

创建独立 ROS 2 功能包：

    dual_lidar_fusion/

    ├── CMakeLists.txt
    ├── package.xml
    ├── README.md
    │
    ├── include/
    │   └── dual_lidar_fusion/
    │       ├── fusion_node.hpp
    │       ├── calibration_node.hpp
    │       ├── scan_processor.hpp
    │       ├── pointcloud_processor.hpp
    │       └── fusion_utils.hpp
    │
    ├── src/
    │   ├── main.cpp
    │   ├── fusion_node.cpp
    │   ├── calibration_node.cpp
    │   ├── scan_processor.cpp
    │   ├── pointcloud_processor.cpp
    │   └── fusion_utils.cpp
    │
    ├── config/
    │   ├── fusion.yaml
    │   └── extrinsics.yaml
    │
    ├── launch/
    │   └── fusion.launch.py
    │
    └── test/
        ├── test_scan_processor.cpp
        ├── test_pointcloud_processor.cpp
        ├── test_transform.cpp
        └── test_fusion.cpp

标定功能可以独立为单独的可执行程序，但第一版建议保持在同一个功能包内。

## 7. YAML 参数配置

fusion.yaml：

    dual_lidar_fusion:
      ros__parameters:

        lidar1_topic: "/lidar1/scan"
        lidar2_topic: "/lidar2/scan"

        output_topic: "/lidar/points_fused"

        target_frame: "base_link"

        lidar1_frame: "lidar1_link"
        lidar2_frame: "lidar2_link"

        sync_queue_size: 10
        max_sync_interval: 0.02

        min_range: 0.10
        max_range: 15.0

        enable_voxel_filter: false
        voxel_leaf_size: 0.03

        publish_rate_limit: 15.0

        enable_motion_compensation: false

extrinsics.yaml：

    extrinsics:
      lidar1:
        parent_frame: "base_link"
        child_frame: "lidar1_link"
        translation:
          x: 0.0
          y: 0.0
          z: 0.0
        rotation:
          roll: 0.0
          pitch: 0.0
          yaw: 0.0

      lidar2:
        parent_frame: "base_link"
        child_frame: "lidar2_link"
        translation:
          x: 0.0
          y: 0.0
          z: 0.0
        rotation:
          roll: 0.0
          pitch: 0.0
          yaw: 0.0

注意：上述零值仅作为配置文件模板占位符，不代表真实外参。

正式运行时必须使用实际测量或标定结果。

## 8. ROS 2 依赖

需要使用：

- rclcpp
- sensor_msgs
- geometry_msgs
- tf2
- tf2_ros
- tf2_sensor_msgs
- laser_geometry
- message_filters
- pcl_ros
- pcl_conversions
- PCL

Ubuntu 22.04 + ROS 2 Humble。

安装命令：

    sudo apt install \
      ros-humble-rclcpp \
      ros-humble-sensor-msgs \
      ros-humble-geometry-msgs \
      ros-humble-tf2 \
      ros-humble-tf2-ros \
      ros-humble-tf2-sensor-msgs \
      ros-humble-laser-geometry \
      ros-humble-message-filters \
      ros-humble-pcl-ros \
      ros-humble-pcl-conversions \
      libpcl-dev

## 9. 测试要求

### 9.1 单雷达测试

分别验证：

- 两路 LaserScan 是否正常。
- 时间戳是否连续。
- frame_id 是否正确。
- 扫描频率是否稳定。
- ranges 是否存在异常。

### 9.2 外参标定测试

在两个雷达共同观测到的环境中：

- 分别显示两路点云。
- 应用标定外参。
- 观察公共墙面是否重合。
- 更换机器人位置后重复验证。
- 检查是否存在沿墙方向的系统性错位。

输出标定误差报告。

### 9.3 静态融合测试

机器人静止：

- 验证同步器是否正常。
- 验证 TF 是否正确。
- 验证两路点云是否统一到 base_link。
- 验证融合结果是否正确。
- 验证 RViz2 显示效果。

### 9.4 动态融合测试

机器人执行：

- 直线运动。
- 原地旋转。
- 转弯运动。

观察：

- 点云重影。
- 点云拖影。
- 两雷达数据错位。
- TF 时间查询异常。
- 消息延迟。

如果存在明显运动畸变，应分析是否需要逐束运动补偿。

### 9.5 长时间运行测试

至少检查：

- 节点是否持续运行。
- 是否发生内存持续增长。
- 是否出现 TF 错误。
- 是否发生消息堆积。
- 是否出现同步超时。
- 输出频率是否稳定。
- CPU 占用是否合理。

## 10. 质量监控与日志

节点应输出以下运行统计信息：

| 指标 | 说明 |
|---|---|
| lidar1 接收频率 | 雷达 1 输入频率 |
| lidar2 接收频率 | 雷达 2 输入频率 |
| sync_success | 成功同步次数 |
| sync_drop | 同步丢弃次数 |
| avg_sync_delta | 平均时间差 |
| max_sync_delta | 最大时间差 |
| transform_failure | TF 失败次数 |
| invalid_point_count | 无效点数量 |
| fused_point_count | 融合后点数 |
| publish_frequency | 输出频率 |

日志需要区分 INFO、WARN、ERROR。

不要在每一帧中大量打印 INFO 日志，避免影响运行性能。

## 11. 开发阶段和交付要求

### 阶段一：项目初始化

完成：

- ROS 2 功能包创建。
- CMakeLists.txt。
- package.xml。
- 依赖检查。
- 基础节点创建。
- 参数配置读取。

交付：

能够正常编译和运行的功能包。

### 阶段二：外参标定

完成：

- 双雷达数据采集。
- 数据预处理。
- 公共特征提取。
- 外参优化。
- 标定结果保存。
- 标定结果验证。

交付：

可独立运行的标定程序及外参 YAML。

如果没有真实雷达数据，先使用合成数据验证算法，不得声称完成了真实雷达标定。

### 阶段三：基础融合

完成：

- 双 LaserScan 订阅。
- ApproximateTime 同步。
- LaserScan 转 PointCloud2。
- TF 坐标变换。
- PCL 点云合并。
- PointCloud2 发布。

交付：

能够运行的双雷达融合节点。

### 阶段四：测试与优化

完成：

- RViz2 可视化。
- 静态环境验证。
- 动态环境验证。
- 异常处理。
- 性能分析。

交付：

完整测试报告和可运行代码。

### 阶段五：运动补偿

在基础融合稳定之后，再实现：

- 扫描逐束时间计算。
- 里程计或 IMU 数据接入。
- 逐束坐标变换。
- 统一参考时刻点云融合。

交付：

支持机器人运动状态的补偿融合版本。

## 12. 验收标准

项目完成后必须满足：

1. 功能包能够在 ROS 2 Humble 下独立编译。
2. 能够订阅两路 LaserScan。
3. 能够正确进行时间同步。
4. 能够加载和使用真实外参。
5. 能够通过 TF 将两个雷达的数据转换到 base_link。
6. 能够将两路点云正确合并。
7. 能够发布 PointCloud2。
8. RViz2 能够显示融合结果。
9. 公共墙面不存在明显系统性错位。
10. TF 异常、消息缺失和无效数据不会导致节点崩溃。
11. 能够提供测试数据、运行命令和测试报告。

没有真实传感器数据时，只能验收软件功能和合成数据测试，不能将真实环境融合精度标记为已验证。

## 13. Agent 执行要求

请严格按照以下要求执行开发任务：

1. 先检查当前工作空间、ROS 2 版本和已安装依赖。
2. 如果当前目录已经存在项目代码，先分析现有工程，不要直接覆盖。
3. 按照上述阶段逐步开发，不要一次性生成大量未经验证的代码。
4. 每个阶段完成后先编译，再进行对应测试。
5. 所有 Topic、Frame、外参和滤波参数均通过 YAML 配置。
6. 不得虚构雷达型号、外参、时间同步结果或实验数据。
7. 不得跳过 TF 坐标系检查。
8. 不得把 ApproximateTime 当成运动补偿。
9. 第一版优先实现直接点云合并，不要引入不必要的复杂算法。
10. 对每个模块提供必要的注释和异常处理。
11. 对无法完成的功能明确说明原因，不得伪造完成状态。
12. 每个阶段完成后提供修改文件清单、编译结果、测试结果和运行方法。

### 最终交付物

- 完整 ROS 2 Humble C++ 功能包。
- 双雷达外参标定程序。
- 外参 YAML 模板。
- 双雷达点云融合节点。
- 参数配置文件。
- Launch 启动文件。
- 单元测试。
- RViz2 配置（如适用）。
- README.md。
- 完整编译和运行说明。
- 测试报告。

**请从阶段一开始执行，逐步完成并验证，不要跳过阶段，也不要在没有真实数据的情况下伪造标定结果。**
