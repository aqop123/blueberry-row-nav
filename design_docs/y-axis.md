修改 SHIFT_Y：引入 LiDAR 横向反馈
先说明：以下只是方案，尚未改代码。我通读了 perception.py、state_machine.py、odom.py、goal_check.py 和设计文档，有两个必须先厘清的符号/参考系问题，否则直接照公式实现会出错。

一、先厘清两个关键问题
1. 现有 d_C 不能按 (d_L - d_R) / 2 重新计算

src/blueberry_row_nav/blueberry_row_nav/perception/perception.py:161-167 中：

d_L = rho_left > 0，d_R = rho_right < 0（有符号法向距离）
实际计算是 d_C = (rho_L + rho_R) / 2 = (|d_L| - |d_R|) / 2
如果直接用有符号的 (d_L - d_R)/2，得到的是垄宽的一半，不是横向偏移。你公式里的 d_L/d_R 必须理解为“左右两侧的无符号距离”，此时它和现有 d_C 等价，所以控制器应直接复用 observation.d_C，不要重算。

符号约定：d_C > 0 表示中心线在机器人左侧，即机器人偏右，要回中心应输出 +v_y（向左）。

2. errors.ey 与 d_C 不是同一参考系，直接相加会“停半路”

errors.ey 是 temp_odom 中相对目标剩余的横向位移，原点在接目标的 t_0 时刻。
d_C 是 base_link 下机器人相对垄中心线的绝对偏移。
举例：目标 Δy = 0.2 m、起始正好居中、K_C = 1，按 e_y = e_y,odom + d_C 控制。理想跟踪下 e_y,odom = 0.2 - y、d_C = -y，于是 e_y = 0.2 - 2y，在 y = 0.1 m 处就收敛了——只走了一半。这说明两项对同一段位移重复计数。

因此必须先把两者换算到同一物理量：要么都表示“相对位移剩余量”，要么都表示“相对垄中心的绝对偏移”。

二、两种可选语义
方案 A：保持现有“相对位移”契约（低风险）
goal.y 仍是相对 t_0 的横移增量，LiDAR 只用于补偿速度积分漂移：

d
C
∗
=
d
C
(
t
0
)
−
Δ
y
,
e
lidar
=
d
C
−
d
C
∗
=
d
C
−
d
C
(
t
0
)
+
Δ
y
,
e
odom
=
e
y
d 
C
∗
​
 =d 
C
​
 (t 
0
​
 )−Δy,e 
lidar
​
 =d 
C
​
 −d 
C
∗
​
 =d 
C
​
 −d 
C
​
 (t 
0
​
 )+Δy,e 
odom
​
 =e 
y
​
 
特点：

Δy = 0 时机器人保持起始横向偏移，不会主动回垄中心，只抑制积分漂移。
不需要改 goal_check 和 /custom_goal 语义。
与你说的“持续沿垄中心行驶”不完全一致。
方案 B：goal.y 解释为“相对垄中心的最终横向偏移”（推荐，符合你的目标）
d
C
∗
=
−
Δ
y
,
e
lidar
=
d
C
+
Δ
y
,
e
odom
=
e
y
+
d
C
(
t
0
)
d 
C
∗
​
 =−Δy,e 
lidar
​
 =d 
C
​
 +Δy,e 
odom
​
 =e 
y
​
 +d 
C
​
 (t 
0
​
 )
特点：

Δy = 0 时机器人会主动回到垄中心；Δy ≠ 0 时停在中心线左侧 Δy 处。
真正实现“LiDAR 横向闭环沿垄中心行驶”。
代价：改变了 /custom_goal 的业务语义，必须同步修改文档和预检：
goal_check.py 中横移距离要用实际位移 dy_eff = Δy + d_C(t_0)（d_C>0 表示机器人偏右，需向左走 d_C）；
max_goal_y、lateral 判定、lateral_sweep_blocked(...)、travel_offset 都要用 dy_eff，否则“起点偏右 + Δy=0”的实际横移没被扫掠预检覆盖，存在安全缺口；
设计文档第 4 节 SHIFT_Y 和 /custom_goal 契约需更新。
建议采用 B；如果你更看重不改动现有目标契约，则选 A。下面以 B 为主线，A 只是把 e_odom/e_lidar 换成上面的相对量。

三、控制律与实现细节
统一融合形式（避免两套项直接相加）：

e
y
c
m
d
=
e
odom
+
clamp
⁡
(
K
C
 
(
e
lidar
−
e
odom
)
,
 
−
L
C
,
 
+
L
C
)
e 
y
cmd
​
 =e 
odom
​
 +clamp(K 
C
​
 (e 
lidar
​
 −e 
odom
​
 ), −L 
C
​
 , +L 
C
​
 )
K_C = 0：完全等价现状；
K_C = 1：完全用 LiDAR（你说的“先单独用 d_C 验证”）；
0 < K_C < 1：融合，K_C 建议从 0.3 ~ 0.5 调。
融合使能门控（不满足则 K_eff = 0，退回纯里程计）：

observation.percep_ok && centerline_valid && left_valid && right_valid
confidence >= conf_slow_thresh
abs(heading_error) <= yaw_tol（保证 LiDAR 法向与车体 Y 轴一致；纯横移且未对齐时会跳过 ALIGN_CENTERLINE，必须门控）
d_C 有限
异常保护：

对融合修正量限幅 L_C，建议 0.10 ~ 0.15 m；
若 |e_lidar - e_odom| > D_max（建议 0.30 m），视为感知异常，本次退回里程计并打日志，避免单帧坏扫描把车拽向树丛。
状态机改动点（controller/state_machine.py）：

accept_goal()：锁存 d_C0 = observation.d_C（仅在中心线有效时）。
SHIFT_Y 分支（当前 229-236 行）：用 e_y_cmd 计算 raw = kp_y * e_y_cmd * speed_scale，侧向净距检查也按 e_y_cmd 的方向判断。
axis_target_reached(SHIFT_Y)、advance() 的 SHIFT_Y 方向选择：融合使能时用 e_y_cmd，否则仍用 errors.ey，避免“轴切换判到位”和“控制目标”不一致。
SETTLING 的 SHIFT_Y 修正候选和 within 判定：同样使用融合后的横向误差，否则 settle 会用纯 odom 把 LiDAR 刚校好的位置又拉回去。
telemetry 增加：d_C、d_C0、ey_odom、e_lidar、e_fused、K_eff、fusion_active、correction，并在进入/退出 SHIFT_Y 时打一条 SHIFT_Y_FUSE ... 事件日志。
新增参数（controller/params.py + 两份 YAML）：

y_lidar_weight：K_C，初值 0.0（先只观测），验证阶段 1.0，最终 0.3~0.5
y_lidar_correction_limit：0.10
y_lidar_divergence_limit：0.30
若同时保留 A/B：y_track_row_center（bool），默认按你确认的语义定
四、分阶段实施
阶段 0（零行为变化）：加参数、d_C0 锁存和 telemetry，K_C = 0。在仿真里手动左/右移动，确认 d_C 符号：机器人向左移动时 d_C 应减小；与真值横向偏移对照。
阶段 1（纯 LiDAR 验证）：K_C = 1，用 SHIFT_Y 做小目标横移，验证“d_C > 0 输出 +v_y”以及最终 |d_C| 收敛；先不跑长距离。
阶段 2（融合）：K_C = 0.3~0.5，跑 TC-02、TC-05、TC-22、TC-25 及完整验收，比较横向误差和过冲。
测试补充：
单测 test_state_machine.py：d_C=+0.1 → vy>0、d_C=-0.1 → vy<0、Δy=0.2 不会在 0.1 处提前停（防重复计数回归）、感知无效时退回 odom、修正量限幅。
仿真新增“初始横向偏 0.1 m + goal=(5,0,0)”用例，断言最终真值横向误差 < 0.05 m 且 |d_C| 收敛。
五、风险提示
d_C 是 EMA 滤波值，存在相位滞后；而 SHIFT_Y 目前没有类似 MOVE_X 的终点制动曲线，接近 y_tol 时可能出现小幅过冲/极限环。阶段 1 如果观察到振荡，建议后续补 decel_y 或降低末端速度。
单侧丢失时 d_C 依赖标称 row_width，有系统偏差，所以融合门控要求双边有效。
本次只改 SHIFT_Y；MOVE_X 期间的横向漂移仍不会纠正。若后续要“全程沿中心”，需要像偏航重对齐那样在 MOVE_X 中插队 AXIS_SWITCH(Y) → SHIFT_Y，属于下一阶段。
方案 B 会改变目标语义和预检范围，这是本次最大的决策点。
需要你确认
选 A（保持相对位移语义） 还是 B（垄中心绝对跟踪，推荐）？
K_C 的验证值和最终值是否按 1.0 → 0.3~0.5 这个节奏？
是否要加“初始横向偏置”的仿真用例（需要 runner/世界支持初始偏移）？