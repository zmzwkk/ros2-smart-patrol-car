# 智能巡检小车：按流程图逐节点看图讲解

> 本文档把整套小车系统拆成 **1 张总图 + 4 张局部流程图 + 1 张端到端时序图**。每一张图下面都按 **“编号节点 → 连线箭头 → 逻辑分支”** 顺藤摸瓜讲解，方便对照流程图一眼看清数据从哪来、怎么加工、流向哪里。

---

## 总览：整车端到端总流程图

看懂整辆车只需要记住两条主脉络：
- **正向控制链（上面往下走）**：用户点目标 → Nav2 规划与跟踪算出速度 `/cmd_vel` → 驱动层 PID 闭环后发串口指令 → STM32 输出 PWM 让电机转动；
- **反向感知链（下面往上回）**：车一动，雷达和 IMU 立刻感知运动变化 → EKF 融合算出 `/odom` → AMCL 修正位置误差 → 反馈给 Nav2 继续算下一帧速度，直到精准到点。

```mermaid
flowchart TD
    UI["1. 交互控制端 (WSL2 RViz2 / Flask Web :5000)"]
    PER["2. 感知与 EKF 融合层 (YDLidar X3 + USB IMU + rf2o + EKF)"]
    LOC["3. 定位与坐标树 (map_server + AMCL + TF2)"]
    NAV["4. Nav2 规划与控制 (bt_navigator + planner + controller + smoother)"]
    ACT["5. 执行层 (stm32_driver_node + STM32 + L298N + 4xTT电机)"]
    PHY["物理运动反馈 (车体位移与转向)"]

    UI -->|"2D Pose Estimate /initialpose"| LOC
    UI -->|"2D Goal Pose /goal_pose"| NAV
    PER -->|"/scan 与 /odom 与 TF: odom -> base_footprint"| LOC
    PER -->|"/scan 与 /odom"| NAV
    PER -->|"/imu/data 角速度 wz 闭环反馈"| ACT
    LOC -->|"/map 与 TF: map -> odom"| NAV
    LOC -->|"/particle_cloud 粒子群显示"| UI
    NAV -->|"/cmd_vel 目标线速度与角速度"| ACT
    ACT -->|"4路差速 PWM 驱动"| PHY
    PHY -.->|"环境激光扫描与车身旋转被传感器采集"| PER
```

---

## 第一章：流程图 1 —— 感知与 EKF 融合层（怎么算出 `/odom`？）

**对应启动文件**：[car_bringup.launch.py](../ros2_ws/src/patrol_car_bringup/launch/car_bringup.launch.py)

```mermaid
flowchart TD
    HW1["1A. YDLidar X3 (/dev/ydlidar, 180度反装)"] --> N1["2A. ydlidar_ros2_driver_node (10Hz)"]
    N1 -->|"/scan 分路1: 算平面线速度"| N2["3A. rf2o_laser_odometry (publish_tf=False)"]
    N1 -->|"/scan 分路2与3: 送往AMCL与local_costmap"| OUT_SCAN["对外输出 /scan"]

    HW2["1B. Type-C USB IMU (/dev/imu_usb, 0x7E 0x23)"] --> N3["2B. usb_imu_node (30Hz, 开机30帧零偏校准)"]
    N3 -->|"/imu/data_raw"| N4["3B. imu_filter_madgwick (use_mag=false)"]
    N4 -->|"/imu/data 分路1: vyaw 角速度"| EKF["4. ekf_filter_node (20Hz, 2D模式)"]
    N4 -->|"/imu/data 分路2: wz 送底盘PID闭环"| OUT_IMU["送往 stm32_driver_node"]

    N2 -->|"/odom_rf2o 只取 vx, vy (odom0_differential=false)"| EKF
    EKF -->|"/odom 话题"| OUT_ODOM["5A. 供 Nav2 / Web / SLAM 使用"]
    EKF -->|"TF: odom -> base_footprint"| OUT_TF["5B. 接入全局 TF2 坐标树"]
```

### 按流程图编号逐框看懂

1. **左路起点 `1A → 2A`（激光雷达采集）**
   - 硬件 `YDLidar X3`（接 `/dev/ydlidar`，`115200 bps`）在车顶水平旋转，实际装配相对车头反装了 **180°**（外参写在静态 TF `yaw=3.14159`）。
   - `ydlidar_ros2_driver_node` 按 [ydlidar_x3.yaml](../ros2_ws/src/patrol_car_bringup/config/ydlidar_x3.yaml) 把无效/超量程距离转为 `inf`（`invalid_range_is_inf: true`），以约 10~11.7 Hz 发布 `/scan`。
   - **看图分叉**：`/scan` 出来后一分为三——主路留在本层算速度，另两路直接送入第 3 章给 `amcl` 定位和 `local_costmap` 避障。

2. **左路中间 `3A`（`rf2o_laser_odometry` 激光里程计）**
   - 把相邻两帧 `/scan` 轮廓做距离流匹配，算出车体自身坐标系下的移动速度 `(vx, vy)`，以 10 Hz 发在 `/odom_rf2o`。
   - **关键连线细节**：节点设了 `publish_tf: False`，它不抢发坐标系，只乖乖把速度喂给第 4 步的 EKF；且 `vx, vy` 是在修补后的车体坐标系（$T_{\text{old}}^{-1} T_{\text{new}}$）下计算，完全不受雷达 180° 反装干扰。

3. **右路起点 `1B → 2B`（USB IMU 原始采集与零偏校准）**
   - `Type-C USB IMU` 从 `/dev/imu_usb` 发出 `0x7E 0x23` 协议帧。
   - [usb_imu_node.py](../ros2_ws/src/patrol_car_bringup/patrol_car_bringup/usb_imu_node.py) 批量读取串口并做 **开机 30 帧静止陀螺仪均值校准**（扣掉静态零漂），按 30 Hz 发布 `/imu/data_raw`。
   - **注意 Launch 互斥开关**：由于启动参数默认 `imu_source='usb'`，STM32 驱动节点侧的板载 IMU 发布会被自动关掉，防止两个节点抢发 `/imu/data_raw`。

4. **右路中间 `3B`（Madgwick 姿态滤波）**
   - `imu_filter_madgwick` 按 [imu_filter.yaml](../ros2_ws/src/patrol_car_bringup/config/imu_filter.yaml)（`use_mag: false` 屏蔽室内磁场干扰），利用重力方向约束陀螺仪漂移，输出干净的 `/imu/data`。
   - **看图分叉**：`/imu/data` 一路往下送入 EKF 参与融合，另一路直接分给第 4 章的底盘节点作角速度闭环反馈。

5. **核心汇合点 `4 → 5A/5B`（`ekf_filter_node` 融合输出）**
   - 按 [ekf.yaml](../ros2_ws/src/patrol_car_bringup/config/ekf.yaml) 配置，EKF 以 **20 Hz** 在 2D 模式下把两路最稳的分量拼起来：
     - 从左路 `/odom_rf2o` **只拿平面线速度 `[vx, vy]`**（关闭位置微分 `odom0_differential: false`）；
     - 从右路 `/imu/data` **只拿 Z 轴角速度 `vyaw`**。
   - 最终把结果重映射为 `/odom`（见 [car_bringup.launch.py](../ros2_ws/src/patrol_car_bringup/launch/car_bringup.launch.py#L258)），并唯一发布动态 TF **`odom -> base_footprint`**。

---

## 第二章：流程图 2 —— 地图、AMCL 定位与 TF 坐标树闭环

**对应配置**：[car_bringup.launch.py](../ros2_ws/src/patrol_car_bringup/launch/car_bringup.launch.py#L175-L202) & [nav2_params_humble.yaml](../ros2_ws/src/patrol_car_bringup/config/nav2_params_humble.yaml#L2-L48)

```mermaid
flowchart TD
    MAP_YAML["my_map3.yaml (320x329 去噪地图)"] --> MAPSRV["1. map_server"]
    MAPSRV -->|"/map (QoS: Transient Local)"| AMCL["3. amcl (200~600 粒子, likelihood_field)"]
    MAPSRV -->|"/map"| GCOST["送往 global_costmap"]

    RVIZ_INIT["2. RViz2 2D Pose Estimate (/initialpose)"] --> AMCL
    SCAN_IN["来自第1章的 /scan"] --> AMCL

    AMCL -->|"/particle_cloud (QoS: Best Effort)"| RVIZ_CLOUD["RViz2 ParticleCloud 粒子群可视化"]
    AMCL -->|"动态发布 TF: map -> odom (吸收累积漂移)"| MAP_FRAME["map"]

    subgraph TF_TREE["完整 REP-105 TF2 坐标树"]
        MAP_FRAME -->|"AMCL 动态"| ODOM_FRAME["odom"]
        ODOM_FRAME -->|"EKF 动态"| BF["base_footprint (z=0)"]
        BF -->|"静态 z=0.05m"| BL["base_link"]
        BL -->|"静态 x=0.04m, z=0.10m, yaw=3.14159"| LASER["laser (180度反装)"]
        BL -->|"静态 z=0.06m"| IMU["imu_link"]
    end
```

### 按流程图节点逐框看懂

1. **`map_server`（节点 1）**
   - 启动时读取树莓派 `/home/ros2/maps/my_map3.yaml`（分辨率 0.05 m），以 **`Transient Local`** QoS 只发一次 `/map`（地图数据持久化缓存，后连上的 RViz2 切到 `Transient Local` 即可收到）。
2. **`/initialpose`（节点 2）**
   - 正常启动时 [nav2_params_humble.yaml](../ros2_ws/src/patrol_car_bringup/config/nav2_params_humble.yaml#L42-L47) 配了 `set_initial_pose: true` 默认初始化在 `(0, 0, 0)`；如果在 RViz2 拖拽 `2D Pose Estimate` 箭头，会向 `/initialpose` 发一条初始位姿消息，重置粒子初始聚集区。
3. **`amcl`（节点 3）**
   - 把 `/map`（先验墙体）、`/scan`（实时雷达点）和 `/initialpose` 结合：小车每移动 `0.15 m` 或转过 `0.15 rad`，按似然场给 `200~600` 个粒子打分、重采样，并在 `/particle_cloud`（`nav2_msgs/msg/ParticleCloud`，`Best Effort`）发出来供 RViz2 观察收敛情况。
4. **整棵 TF2 坐标树（右下方子图）**
   - 这是定位与导航的**几何骨架**：静态变换由底盘 `car_bringup.launch.py` 的 3 个 `static_transform_publisher` 固定死；两个动态关节各司其职——`odom -> base_footprint` 由 EKF 负责**局部平滑**，`map -> odom` 由 AMCL 负责**全局纠偏**。

---

## 第三章：流程图 3 —— Nav2 决策、规划、平滑与脱困（怎么算出 `/cmd_vel`？）

**对应文件**：[navigation.launch.py](../ros2_ws/src/patrol_car_bringup/launch/navigation.launch.py) & [nav2_params_humble.yaml](../ros2_ws/src/patrol_car_bringup/config/nav2_params_humble.yaml)

```mermaid
flowchart TD
    LM1["lifecycle_manager_localization (bond_timeout=0.0)"] -.->|"管理 map_server, amcl"| MAPSRV2["定位组"]
    LM2["lifecycle_manager_navigation (bond_timeout=0.0)"] -.->|"管理 5 个导航核心节点"| BT

    GOAL["1. RViz2 2D Goal Pose (/goal_pose)"] --> BT["2. bt_navigator (100ms 行为树周期)"]

    MAP_IN["/map"] --> GCOST["3A. global_costmap (static + inflation 0.22m, 0.5Hz)"]
    GCOST --> PLANNER["3B. planner_server (NavfnPlanner)"]
    BT <-->|"请求/返回全局路径 /plan"| PLANNER

    SCAN2["/scan (min_range=0.18m, inf_is_valid=True)"] --> LCOST["4A. local_costmap (3x3m 滚动窗, 3Hz)"]
    LCOST --> CTRL["4B. controller_server (RegulatedPurePursuit, 6Hz)"]
    BT <-->|"沿 /plan 局部追踪"| CTRL

    CTRL -->|"正常路径分支: /cmd_vel_nav"| SMOOTH["5. velocity_smoother (10Hz, 加减速限幅)"]
    SMOOTH -->|"/cmd_vel (vx<=0.28, vth<=0.85)"| OUT_CMD["输出至第4章 stm32_driver_node"]

    BT <-->|"异常卡死分支 (25s位移<0.2m)"| BEHAV["6. behavior_server (spin / backup / wait, 6Hz)"]
    BEHAV -->|"直接接管 /cmd_vel"| OUT_CMD
```

### 按流程图主干与分支逐框看懂

1. **顶部管控：`lifecycle_manager` 独立 7 节点设计**
   - 全栈去掉单容器 `composition` 束缚，拆成 7 个独立 Linux 进程；两个管理器把 `bond_timeout` 设为 `0.0`，避免树莓派瞬时 CPU 毛刺导致心跳看门狗误杀 `velocity_smoother`。
2. **主干上半段 `1 → 2 → 3A/3B`（全局路线规划）**
   - 用户在 RViz2 点 `2D Goal Pose`，`bt_navigator` 唤醒 `planner_server`。
   - `planner_server` 在 `global_costmap`（仅叠加 `static_layer` + `0.22 m` 膨胀层，0.5 Hz 更新省 CPU）上用 `NavfnPlanner` 搜索出贴近走廊中心线的全局路径 `/plan`。
3. **主干下半段 `4A/4B → 5`（局部纯追踪 + 速度平滑）**
   - `controller_server`（6 Hz）读取实时更新的 **`3×3 m` `local_costmap`**（用 `obstacle_min_range: 0.18 m` 过滤车身自遮挡，靠 `inf_is_valid: True` 擦除已移走障碍）。
   - 局部控制器 **Regulated Pure Pursuit（纯追踪）** 盯着前方 `0.55 m` 路径点计算转向曲率：若夹角 $> 0.55\text{ rad}$ 先开启 `use_rotate_to_heading` 原地对齐（`0.75 rad/s`），对准后以 `0.26 m/s` 前行，弯道自动降速并做 `0.6 s` 前向碰撞检测。
   - **重映射接力**：`controller_server` 算出的速度输出到 `/cmd_vel_nav`，再经过 `velocity_smoother`（10 Hz）把线加速度钳在 `±1.5 m/s²`、角加速度钳在 `±2.0 rad/s²`，变成平滑的 `/cmd_vel`。
4. **右侧异常分支 `2 ↔ 6`（卡死自救脱困）**
   - 当进度检查器发现小车连续 25 秒挪动不到 `0.20 m`，行为树切入恢复分支，`behavior_server` **不经过平滑器、直接向 `/cmd_vel` 发指令**执行原地旋转（`spin`）、倒退（`backup`）或等待（`wait`），脱困后再重新全局规划。

---

## 第四章：流程图 4 —— 底盘闭环、串口协议与 STM32 电机执行

**对应代码**：[stm32_driver_node.py](../ros2_ws/src/patrol_car_bringup/patrol_car_bringup/stm32_driver_node.py)、[bsp_usart.c](../stm32_firmware/bsp_usart.c)、[bsp_motor.c](../stm32_firmware/bsp_motor.c)、[main.c](../stm32_firmware/main.c)

```mermaid
flowchart TD
    CMD_IN["1A. 来自Nav2/Web的 /cmd_vel (vx, vth)"] --> LOOP["2. stm32_driver_node 20Hz 控制循环"]
    IMU_IN["1B. 来自第1章 /imu/data 的实测 wz"] --> LOOP
    TO_CHK{"超过 0.5s 未收新指令?"}
    LOOP --> TO_CHK
    TO_CHK -->|"是: 安全急停"| ZERO["下发 (0.0, 0.0)"]
    TO_CHK -->|"否: 判断工况"| MODE{"|vx| >= 0.05 m/s ?"}

    MODE -->|"是 (行进中转向)"| MOVE_PID["3A. 温和PI + no_rev_max 限幅 + invert_move=False"]
    MODE -->|"否 (原地旋转)"| SPIN_PID["3B. 强破静摩擦PI + tx_vx=0 + invert_spin=True"]

    ZERO --> PACK["4. 打包 8 字节大端串口帧 (0xAA 0x55 vx_mm vth_mrad sum 0x0D)"]
    MOVE_PID --> PACK
    SPIN_PID --> PACK

    PACK -->|"/dev/stm32_car (115200 bps)"| STM_RX["5. STM32 USART1_IRQHandler 中断解包校验"]
    STM_RX --> STM_WDG["6. 主循环 + SysTick 500ms 超时停车看门狗"]
    STM_WDG --> KIN["7. Motor_SetVelocity 四轮差速逆解 (L=0.16m)"]
    KIN --> DZ["8. apply_deadzone 32% 起转死区补偿 (320~1000)"]
    DZ --> PWM["9. TIM2 9kHz PWM (ENA/ENB) + PB12~15 方向 -> L298N -> 4xTT电机"]
```

### 按流程图节点与分支逐框看懂

1. **双路输入汇入与上位机超时开关（`1A/1B → 2 → TO_CHK`）**
   - `stm32_driver_node` 每 `50 ms`（20 Hz）执行一次 `control_loop`。若超过 `cmd_timeout = 0.5 s` 没收到新 `/cmd_vel`（比如节点崩溃或遥控松手），直接强制发 `(0.0, 0.0)`。
2. **核心双工况分支（`MODE → 3A vs 3B`）**
   - **行进转向分支（`3A`，`|vx| >= 0.05`）**：切用温和 PI（`ff=1.2, kp=0.9, ki=1.8`），并通过 `no_rev_max` 锁死内侧轮不反转，彻底避免跨过 STM32 `±32%` PWM 零点台阶产生前后抽搐；极性不反转（`invert_move_angular_vel=False`）。
   - **原地旋转分支（`3B`，`|vx| < 0.05`）**：锁住 `tx_vx = 0.0` 并切到强力 PI（`ff=1.5, kp=1.5, ki=5.5, max=5.0`），靠积分项平稳顶破 4WD 横向搓地静摩擦并稳住角速度；极性取反（`invert_spin_angular_vel=True`）精准匹配当前 L298N 线序。
3. **打包与串口传输（`4 → 5`）**
   - 把 `vx`、`vth` 放大 1000 倍为 `int16`（`mm/s`、`mrad/s`），加上帧头 `0xAA 0x55`、累加和与帧尾 `0x0D` 凑成 8 字节，通过 USB 转 TTL（`udev` 固定 `/dev/stm32_car`）发往 STM32。
   - 当使用 USB IMU 时，该节点的后台串口读线程每 `0.5 s` 只做 `reset_input_buffer()` 并休眠，几乎不占 CPU。
4. **STM32 下位机执行链路（`5 → 6 → 7 → 8 → 9`）**
   - `USART1_IRQHandler` 中断状态机收齐 8 字节且校验通过后置位标志；
   - 主循环收到新指令同时喂狗，若超出 `CMD_TIMEOUT_MS = 500 ms` 未收到树莓派帧立刻 `Motor_Stop()`；
   - `Motor_SetVelocity()` 算出左右轮线速度 $v_L = v_x - \frac{v_\theta L}{2}$、$v_R = v_x + \frac{v_\theta L}{2}$；
   - `apply_deadzone()` 把有效占空比线性映射到 `[320, 1000]`，最后由 `TIM2`（9 kHz）与 `GPIOB` 推挽输出驱动 L298N 带动 4 路 TT 马达转动。

---

## 第五章：一次完整导航的端到端时序图

下面这张时序图按 **时间先后顺序** 把上面 4 张流程图串成一个实时运转循环，面试时如果被问“点击目标点之后系统内部发生了什么”，直接按这张图从上往下念一遍就是满分回答：

```mermaid
sequenceDiagram
    participant U as RViz2 (WSL2)
    participant N as Nav2 (bt / planner / RPP / smoother)
    participant D as stm32_driver_node
    participant M as STM32 + 4xTT电机
    participant S as YDLidar + USB IMU + rf2o + EKF
    participant A as AMCL

    U->>N: 1. 发送 2D Goal Pose (/goal_pose)
    N->>N: 2. planner_server 基于 global_costmap 生成 /plan
    loop 实时闭环控制 (RPP 6Hz -> Smoother 10Hz -> Driver 20Hz)
        N->>D: 3. 经 /cmd_vel_nav 平滑后发布 /cmd_vel (vx, vth)
        S->>D: 4. 提供最新 /imu/data 实测角速度 wz
        D->>D: 5. YawRatePID 按原地/行进双模式计算闭环输出
        D->>M: 6. 发送 8 字节校验串口帧 (0xAA 0x55 ... 0x0D)
        M->>M: 7. 差速逆解 + 32%死区补偿 + 9kHz PWM 驱动小车移动
        M-->>S: 8. 车体产生真实位移与旋转，被雷达与 IMU 采集
        S->>N: 9. 融合输出新 /odom 与 /scan (更新 local_costmap)
        S->>A: 10. 传入 /scan 与 odom 增量，AMCL 重采样修正 TF: map -> odom
    end
    N-->>U: 11. 进入容差范围 (xy<=0.25m, yaw<=0.30rad)，导航到达终点
```

---

### 配套文档索引

- 项目主页与快速上手：[README.md](../README.md)
- 核心源码精讲与实车排障全记录：[architecture_and_troubleshooting.md](architecture_and_troubleshooting.md)
