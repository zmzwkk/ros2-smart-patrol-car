# 智能巡检小车：核心链路、核心代码与全过程排障总结

> 本文档面向 **树莓派 4B（ROS2 Humble）+ STM32F103C6T6 + L298N + 4×无编码器 TT 电机 + YDLidar X3 + Type-C USB IMU** 实车系统，完整整理从感知建图、里程计融合、Nav2 自主导航到硬件执行的全链路架构、关键源码与配置文件、以及开发联调过程中遇到的全部典型问题与最终落地方案。

---

## 系统总览与最终实测指标

### 硬件与平台配置

| 模块 | 规格 / 接线 / 挂载 | 关键约束与说明 |
|---|---|---|
| 上位机 | 树莓派 4B（4 GB RAM，**0 MB Swap**），`ROS2 Humble` | 无 Swap 分区，C++ 模板包不可多核并行编译，且需严格控制 CPU 负载 |
| 下位机 | `STM32F103C6T6`（`/dev/stm32_car`，`115200 bps`） | `USART1` 收发协议帧，`TIM2` 9 kHz PWM 输出（`PA1->ENA`，`PA0->ENB`）+ `PB12~PB15` 方向 |
| 驱动与底盘 | 1× `L298N` + 4× 无编码器 TT 直流电机（左右各两轮并联） | 实测 `L298N` 的使能脚与方向脚存在左右交叉接线；`apply_deadzone` 起转死区为 `32%`（`320/1000`） |
| 激光雷达 | `YDLidar X3`（`/dev/ydlidar`，`115200 bps`） | 物理安装相对车头 **180° 反装**（`x=0.04 m, z=0.10 m, yaw=3.14159 rad`） |
| 惯性单元 | Type-C 串口 USB IMU（`/dev/imu_usb`，`0x7E 0x23` 协议） | 自动波特率探测，30 Hz 输出原始角速度/加速度并做 30 帧静止零偏校准 |
| 交互端 | 浏览器 Web 控制台（`:5000`）+ WSL2 `RViz2` | 浏览器负责摇杆遥控/切模式/保存地图；WSL2 RViz2 负责下发初始位姿、目标点与实时监控 |

### 最终实测稳态指标（2026-12-10 实车部署验证）

- **Nav2 启动稳定性**：7 个核心节点全部独立进程运行，**14 秒内激活**，无 `bond` 心跳误杀崩溃。
- **整机 CPU 余量**：`70.5% ~ 73.8%` 空闲（`rf2o_laser_odometry` 从 41.2% 降至 `2.9% ~ 3.5%`）。
- **话题频率与里程计精度（4 秒静止实测）**：
  - `/scan`：`11.7 Hz`
  - `/odom_rf2o`：`10.0 Hz`
  - `/odom`（EKF 输出）：`13.7 Hz`，4 秒漂移仅 `0.0010 m`（1 mm）、偏航漂移 `-0.02°`
- **实车导航效果**：支持 WSL2 RViz2 指定 `2D Pose Estimate` 后显示 AMCL 粒子群，并通过 `2D Goal Pose` 完成长距离直行、原地调头与避障自主导航。

---

## 第一部分：核心系统链路

### 1.1 端到端数据与控制流全景图

```mermaid
flowchart TD
    subgraph UI["1. 交互与可视化层 (WSL2 / 浏览器)"]
        RVIZ["WSL2 RViz2 (2D Pose Estimate / 2D Goal Pose / ParticleCloud)"]
        WEB["浏览器 Web 控制台 (:5000)"]
    end

    subgraph SENSORS["2. 感知与 EKF 融合层 (car_bringup.launch.py)"]
        LIDAR["YDLidar X3 (/dev/ydlidar, 180度反装)"] --> YDL["ydlidar_ros2_driver_node"]
        YDL -->|"/scan (10~11.7Hz, laser)"| RF2O["rf2o_laser_odometry (Release, 车体系线速度)"]
        USBIMU["Type-C USB IMU (/dev/imu_usb, 0x7E 0x23)"] --> IMUNODE["usb_imu_node (30Hz, 零偏校准)"]
        IMUNODE -->|"/imu/data_raw"| MADGWICK["imu_filter_madgwick (use_mag=false)"]
        RF2O -->|"/odom_rf2o (vx, vy)"| EKF["ekf_filter_node (20Hz, 2D模式)"]
        MADGWICK -->|"/imu/data (vyaw)"| EKF
        EKF -->|"/odom + TF: odom -> base_footprint"| TF_OUT["本地里程计与坐标树"]
        WEBCTRL["web_control_node (Flask :5000)"] <--> WEB
    end

    subgraph NAV2["3. 定位与自主导航层 (navigation.launch.py, 7节点独立进程)"]
        MAPSRV["map_server (my_map3.yaml)"] -->|"/map (Transient Local)"| AMCL["amcl (200~600粒子, likelihood_field)"]
        YDL -->|"/scan"| AMCL
        RVIZ -->|"/initialpose"| AMCL
        AMCL -->|"/particle_cloud (Best Effort)"| RVIZ
        AMCL -->|"TF: map -> odom"| TF_OUT

        RVIZ -->|"/goal_pose"| BT["bt_navigator (行为树总控)"]
        MAPSRV -->|"/map"| GCOST["global_costmap (static + inflation 0.22m)"]
        GCOST --> PLANNER["planner_server (NavfnPlanner)"]
        BT <-->|"全局路径 /plan"| PLANNER

        YDL -->|"/scan"| LCOST["local_costmap (3x3m, obstacle + inflation 0.22m)"]
        LCOST --> CTRL["controller_server (RegulatedPurePursuit, 6Hz)"]
        BT <-->|"局部跟踪"| CTRL
        BT <-->|"脱困恢复 (spin/backup/wait)"| BEHAV["behavior_server (6Hz)"]

        CTRL -->|"/cmd_vel_nav"| SMOOTH["velocity_smoother (10Hz, 限速/加减速)"]
        SMOOTH -->|"/cmd_vel"| DRIVER
        BEHAV -->|"/cmd_vel"| DRIVER
        WEBCTRL -.->|"遥控/急停 /cmd_vel"| DRIVER
    end

    subgraph ACT["4. 底盘闭环控制与硬件执行层"]
        MADGWICK -->|"/imu/data (wz 闭环反馈)"| DRIVER["stm32_driver_node (20Hz, 双模式 YawRatePID)"]
        DRIVER -->|"8字节串口帧 0xAA 0x55 ... 0x0D (/dev/stm32_car, 115200)"| STM32["STM32F103C6T6 (USART1 中断解包)"]
        STM32 -->|"差速逆解 + 32%死区补偿 (TIM2 9kHz PWM + PB12~15)"| L298N["L298N 驱动板"]
        L298N --> MOTORS["4x 无编码器 TT 直流电机 (左并联 / 右并联)"]
    end
```

---

### 1.2 四大核心子链路拆解

#### 子链路 1：无编码器感知与 EKF 里程计融合链路
由于 TT 电机未安装编码器，系统无法通过轮速脉冲计算位移，因此采用 **“激光扫描匹配线速度 + IMU 陀螺仪角速度”** 的多传感器融合方案：
1. **激光原始扫描**：`ydlidar_ros2_driver_node` 驱动 YDLidar X3 以 10 Hz 扫描环境，将超出有效范围或无效反射的数据标为 `inf`（`invalid_range_is_inf: true`），发布到 `/scan`（`frame_id: laser`）。
2. **激光里程计（车体系线速度）**：`rf2o_laser_odometry` 基于相邻两帧 `/scan` 计算平面运动，以 10 Hz 发布 `/odom_rf2o`（`publish_tf: False`）。经源码修补后，其 `twist` 在 **机器人车体坐标系**下计算并填充对角协方差。
3. **USB IMU 与滤波**：`usb_imu_node` 从 `/dev/imu_usb` 解析 `0x7E 0x23` 帧，开机静止校准 30 帧陀螺仪零偏后以 30 Hz 发布 `/imu/data_raw`；随后 `imu_filter_madgwick`（`use_mag: false`、`publish_tf: false`）滤波输出 `/imu/data`。
4. **EKF 融合输出**：`ekf_filter_node`（20 Hz，`two_d_mode: true`）将 `/odom_rf2o` 的 **直接车体线速度 `[vx, vy]`** 与 `/imu/data` 的 **Z 轴角速度 `vyaw`** 进行融合，对外统一发布 `/odom` 并广播 `odom -> base_footprint` 动态 TF。

#### 子链路 2：地图、AMCL 定位与完整 TF 坐标树链路
1. **静态地图分发**：`map_server` 加载 `/home/ros2/maps/my_map3.yaml`（清理噪点后的 320×329 栅格图，分辨率 0.05 m），采用 **`Transient Local`** 持久化 QoS 发布 `/map`，保证晚启动的节点或 RViz2 都能拉取完整底图。
2. **AMCL 粒子滤波定位**：`amcl` 订阅 `/map`、`/scan` 和 `/initialpose`，采用 `DifferentialMotionModel` 与 `likelihood_field` 观测模型（粒子数 `200 ~ 600`，`max_beams: 45`）。
   - 启动时 `set_initial_pose: true` 默认以 `(0, 0, 0)` 初始化，当用户移动或重设 `2D Pose Estimate` 时，`amcl` 在满足 `update_min_d: 0.15 m` 或 `update_min_a: 0.15 rad` 后更新粒子分布，以 `Best Effort + Volatile` QoS 发布 `/particle_cloud`（类型 `nav2_msgs/msg/ParticleCloud`），同时广播动态 TF **`map -> odom`**。
3. **完整 TF 坐标树**：
   ```text
   map
    └─(AMCL 动态发布)──▶ odom
                          └─(EKF 动态发布)──▶ base_footprint
                                                └─(静态 z=0.05m)──▶ base_link
                                                                      ├─(静态 x=0.04m, z=0.10m, yaw=3.14159 [180°反装])──▶ laser
                                                                      └─(静态 z=0.06m)──▶ imu_link
   ```

#### 子链路 3：Nav2 规划、控制、平滑与恢复链路
针对树莓派 4B 的算力限制，[navigation.launch.py](../ros2_ws/src/patrol_car_bringup/launch/navigation.launch.py) 放弃了默认的单容器 `component_container_isolated` 架构，改为 **7 个必需核心节点独立进程运行**（省略未用的 `smoother_server` 与 `waypoint_follower`），并将双生命周期管理器的 `bond_timeout` 设为 `0.0`：
1. `bt_navigator` 接收 RViz2 的 `2D Goal Pose`，按行为树调度周期（`100 ms`）协调各服务器。
2. `planner_server` 基于 `global_costmap`（`static_layer + inflation_layer`，0.5 Hz 低频更新，膨胀半径 `0.22 m`）使用 `NavfnPlanner` 生成全局路径 `/plan`（允许 `tolerance: 0.5 m` 容差）。
3. `controller_server`（`6.0 Hz`）运行 `RegulatedPurePursuitController`（纯追踪）：
   - 基于 `local_costmap`（`3×3 m` 滚动窗口，`3.0 Hz` 更新，使用 `/scan` 在 `obstacle_min_range: 0.18 m` 过滤车体自身遮挡，并用 `inf_is_valid: True` 清理无障碍方向射线）；
   - 目标速度 `0.26 m/s`，航向偏差大于 `0.55 rad` 时触发 `use_rotate_to_heading` 原地对齐（`0.75 rad/s`）；
   - 输出话题重映射为 `/cmd_vel_nav`。
4. `velocity_smoother`（`10.0 Hz`）对 `/cmd_vel_nav` 执行加减速与上下限幅（`vx ∈ [-0.20, 0.28] m/s`，`vth ∈ [-0.85, 0.85] rad/s`），输出至 `/cmd_vel`。
5. 当路径阻塞或前进超时时，`behavior_server`（`6.0 Hz`）直接向 `/cmd_vel` 下发 `spin`、`backup`、`drive_on_heading` 或 `wait` 脱困动作。

#### 子链路 4：底盘双模式闭环控制 → 串口通信 → STM32 执行链路
1. **双模式 YawRatePID 闭环（[stm32_driver_node.py](../ros2_ws/src/patrol_car_bringup/patrol_car_bringup/stm32_driver_node.py)）**：
   - 以 20 Hz 对比 `/cmd_vel` 目标角速度 `vth` 与 `/imu/data` 实测陀螺仪角速度 `_imu_wz`，区分 **行进转向（`|vx| ≥ 0.05`）** 与 **原地旋转（`|vx| < 0.05`）**：
     - 行进时使用温和 PI 参数（`ff=1.2, kp=0.9, ki=1.8`）并用轮距计算不反转上限 `no_rev_max`，避免内侧轮跨零反转引发抽搐；极性不反转（`invert_move_angular_vel=False`）。
     - 原地旋转时使用强破静摩擦 PI 参数（`ff=1.5, kp=1.5, ki=5.5, max=5.0`），并将 `tx_vx` 钳为 `0.0`；极性取反（`invert_spin_angular_vel=True`）。
2. **8 字节串口协议帧（`/dev/stm32_car`，`115200`）**：
   ```text
   Byte0   Byte1   Byte2..3        Byte4..5          Byte6                  Byte7
   0xAA    0x55    vx_mm (int16)   vth_mrad (int16)  sum(Byte2..5) & 0xFF   0x0D
   ```
3. **STM32F103C6T6 固件执行**：
   - `USART1_IRQHandler` 中断状态机接收并校验后写入全局 `g_robot_cmd`；
   - `Motor_SetVelocity()` 按轮距 `0.16 m` 做差速逆解（$v_L = v_x - \frac{v_\theta \cdot L}{2}$，$v_R = v_x + \frac{v_\theta \cdot L}{2}$），换算为 `[-1000, 1000]` PWM；
   - `apply_deadzone()` 对绝对值大于 15 的 PWM 线性映射到 `[320, 1000]`（约 32% 起转死区补偿），再通过 `TIM2`（`9 kHz`）+ `GPIOB` 推挽输出驱动 `L298N`。

---

## 第二部分：各层核心代码精讲

### 2.1 底盘与传感器编排：[car_bringup.launch.py](../ros2_ws/src/patrol_car_bringup/launch/car_bringup.launch.py)

关键设计点在于通过条件表达式实现 **USB IMU / STM32 板载 IMU**、**EKF 融合 / 纯 `rf2o` 回退** 的解耦切换，并将雷达 180° 反装与极性拆分参数固化在启动参数中：

```python
# 静态 TF: base_link -> laser (雷达相对底盘前移 4cm、抬高 10cm、水平旋转 180° 反装)
tf_base_to_laser = Node(
    package='tf2_ros',
    executable='static_transform_publisher',
    name='tf_base_to_laser',
    arguments=['--x', '0.04', '--y', '0.0', '--z', '0.10',
               '--roll', '0.0', '--pitch', '0.0', '--yaw', '3.14159',
               '--frame-id', 'base_link', '--child-frame-id', 'laser']
)
```

- 默认 `imu_source='usb'` 时，自动令 `publish_imu = False` 关闭 STM32 端空闲 IMU 发布（见 [car_bringup.launch.py](../ros2_ws/src/patrol_car_bringup/launch/car_bringup.launch.py#L96-L102)），转而启动 `usb_imu_node`（`output_rate_hz: 30, calibrate_gyro_samples: 30`）。
- 明确拆分 `invert_spin_angular_vel='true'` 与 `invert_move_angular_vel='false'`（见 [car_bringup.launch.py](../ros2_ws/src/patrol_car_bringup/launch/car_bringup.launch.py#L71-L78)）。

---

### 2.2 轻量化 7 节点 Nav2 启动：[navigation.launch.py](../ros2_ws/src/patrol_car_bringup/launch/navigation.launch.py)

原装 `nav2_bringup` 默认把全部节点塞进单容器，且无法给 `lifecycle_manager` 透传 `bond_timeout`。重构后直接拉起 7 个独立节点并用 `RewrittenYaml` 动态注入 `map` 路径：

```python
# controller_server 输出到 cmd_vel_nav，velocity_smoother 平滑后再输出到 cmd_vel
controller_node = Node(
    package='nav2_controller', executable='controller_server', name='controller_server',
    parameters=[configured_params],
    remappings=tf_remaps + [('cmd_vel', 'cmd_vel_nav')],
)

velocity_smoother_node = Node(
    package='nav2_velocity_smoother', executable='velocity_smoother', name='velocity_smoother',
    parameters=[configured_params],
    remappings=tf_remaps + [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')],
)

navigation_manager = Node(
    package='nav2_lifecycle_manager', executable='lifecycle_manager',
    name='lifecycle_manager_navigation',
    parameters=[{
        'use_sim_time': use_sim_bool, 'autostart': autostart_bool,
        'bond_timeout': 0.0,  # 关闭 4s 看门狗心跳超时，防止树莓派瞬时负载误杀节点
        'node_names': ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator', 'velocity_smoother'],
    }],
)
```

---

### 2.3 Nav2 核心参数策略：[nav2_params_humble.yaml](../ros2_ws/src/patrol_car_bringup/config/nav2_params_humble.yaml)

结合 `nv2` 标准参数体系与树莓派 4B / 4WD 实车特性，最关键的参数策略如下：

| 模块 | 核心参数与设置 | 设计意图 |
|---|---|---|
| `amcl` | `max_beams: 45`, `min_particles: 200`, `max_particles: 600`, `update_min_d: 0.15`, `update_min_a: 0.15`, `transform_tolerance: 1.5`, `set_initial_pose: true` | 补齐 `likelihood_field` 完整观测参数同时大幅降低粒子束数量，防止树莓派 TF 队列溢出 |
| `controller_server` | `controller_frequency: 6.0`, `RegulatedPurePursuitController`, `desired_linear_vel: 0.26`, `use_rotate_to_heading: true`, `rotate_to_heading_min_angle: 0.55`, `rotate_to_heading_angular_vel: 0.75` | 彻底替代高 CPU 占用的 DWB；大角度偏差先原地单向对准再直行，消除 180° 调头左右摇摆 |
| `local_costmap` | `3×3 m`, `update_frequency: 3.0`, `obstacle_min_range: 0.18`, `raytrace_min_range: 0.18`, `inf_is_valid: True`, `inflation_radius: 0.22` | 过滤车体 18 cm 内近处自遮挡鬼影点，并利用 `inf` 射线及时清空已移开的障碍 |
| `global_costmap` | `plugins: ["static_layer", "inflation_layer"]`, `update_frequency: 0.5`, `inflation_radius: 0.22` | 仅静态层+适度膨胀层，极大降低全局代价地图 CPU 与带宽消耗 |
| `velocity_smoother` | `smoothing_frequency: 10.0`, `max_velocity: [0.28, 0.0, 0.85]`, `max_accel: [1.5, 0.0, 2.0]` | 限制速度与加速度阶跃，保护无编码器底盘不打滑 |

---

### 2.4 里程计融合与 `rf2o` C++ 源码修复

1. **EKF 配置（[ekf.yaml](../ros2_ws/src/patrol_car_bringup/config/ekf.yaml#L15-L38)）**：
   - `frequency: 20.0`，`sensor_timeout: 0.5`。
   - `odom0: /odom_rf2o` 仅勾选车体系线速度 `[vx, vy]`（第 7、8 项 `true`），且 **`odom0_differential: false`**、**`odom0_relative: false`**，彻底杜绝对低频位置做数值微分导致发散。
   - `imu0: /imu/data` 仅勾选角速度 `vyaw`（第 12 项 `true`）。
2. **树莓派端 `rf2o_ros2_MAPIRlab` C++ 补丁**（以 `CMAKE_BUILD_TYPE=Release` 单线程 `-j1` 编译）：
   - `CLaserOdometry2DNode.cpp`：补充非零对角协方差（`pose[0]=pose[7]=0.05, pose[35]=0.10`；`twist[0]=twist[7]=0.02, twist[35]=0.05`，其余未观测维 `1e6`），防止 EKF 协方差矩阵病态或被拒收。
   - `CLaserOdometry2D.cpp`：
     - 将原本在 **180° 反装激光雷达坐标系**下计算线速度的写法，改为基于车体坐标系增量的计算：
       `const Pose3d robot_inc = robot_oldpose_.inverse() * robot_pose_;`
     - 增加帧间隔保护（`0.01 < time_inc_sec < 1.0`）与速度限幅（`lin_speed ∈ [-1.0, 1.0]`，`ang_speed ∈ [-4.0, 4.0]`）；
     - 将每帧 3 条 `RCLCPP_INFO` 高频刷屏降级为 `RCLCPP_DEBUG`。

---

### 2.5 底盘双模式闭环驱动：[stm32_driver_node.py](../ros2_ws/src/patrol_car_bringup/patrol_car_bringup/stm32_driver_node.py)

1. **抗积分饱和与参数可切换的 `YawRatePID`（[L70-L131](../ros2_ws/src/patrol_car_bringup/patrol_car_bringup/stm32_driver_node.py#L70-L131)）**：支持每次 `update()` 传入 `ff/kp/ki/max_out` 并在模式切换时自动重钳位积分上限，转向反向时清零积分。
2. **行进 vs 原地旋转分离控制与硬件交叉极性适配（[L509-L548](../ros2_ws/src/patrol_car_bringup/patrol_car_bringup/stm32_driver_node.py#L509-L548)）**：

```python
is_moving = abs(vx) >= 0.05
if imu_fresh:
    if is_moving:
        tx_vx = vx
        half_base = max(0.02, self.wheel_base_m * 0.5)
        # 限制角速度输出不超过内侧轮保持正转的临界阈值，防止跨过 STM32 ±32% PWM 死区台阶
        no_rev_max = max(0.6, (abs(vx) - self.inner_wheel_min_mps) / half_base)
        eff_max = min(self.turn_pid.max_out, no_rev_max)
        tx_vth = self.turn_pid.update(
            vth, self._imu_wz, dt_ctrl,
            ff=self.moving_turn_pid_ff, kp=self.moving_turn_pid_kp,
            ki=self.moving_turn_pid_ki, max_out=eff_max,
        )
    else:
        tx_vx = 0.0 if abs(vth) >= 0.08 else vx
        tx_vth = self.turn_pid.update(vth, self._imu_wz, dt_ctrl)
invert_now = self.invert_move_angular_vel if is_moving else self.invert_spin_angular_vel
sent_vth = -tx_vth if invert_now else tx_vth
self.send_cmd_to_stm32(tx_vx, sent_vth)
```

3. **串口下行编码与 RX 零占用优化（[L357-L403](../ros2_ws/src/patrol_car_bringup/patrol_car_bringup/stm32_driver_node.py#L357-L403)）**：
   - 使用 `struct.pack('>hh', vx_mm, vth_mrad)` 构造 8 字节协议帧 `0xAA 0x55 ... sum 0x0D`。
   - 当使用 USB IMU（`not self.publish_imu`）时，`serial_read_loop()` 直接每 `0.5 s` 调用 `ser.reset_input_buffer()` 并睡眠，彻底消除原先每秒千次的 1 字节系统调用空转；开启板载 IMU 时也一次读取 `>= 20` 字节整帧块。

---

### 2.6 USB IMU 与 Web 控制性能优化要点

- **[usb_imu_node.py](../ros2_ws/src/patrol_car_bringup/patrol_car_bringup/usb_imu_node.py#L96-L136)**：将串口超时改为 `0.02 s`，`_read_chunk()` 每次批量读取 `max(32, ser.in_waiting)` 字节（取代单字节轮询），默认 `output_rate_hz` 与零偏校准采样降至 30 Hz / 30 帧。
- **[web_control_node.py](../ros2_ws/src/patrol_car_bringup/patrol_car_bringup/web_control_node.py#L449-L843)**：
  - 对 `odom_callback`（`10 Hz`）、`scan_callback`（`4 Hz`）、`imu_data_callback / imu_raw_callback`（`10 Hz`）做时间戳节流；
  - 对 `render_map_png()`（实时 `/map` 与已保存 `.pgm`）和 `list_maps()`（2 秒 TTL，保存地图时立即失效）加缓存，避免前端轮询反复全图编码 PNG；
  - 在 `switch_mode('mapping')` 启动 `slam_mapping.launch.py` 前先调用 `reset_odom_pose()`（优先 `/set_pose` 服务/话题），确保建图原点与姿态归零。

---

### 2.7 STM32 下位机固件核心代码

- **串口中断解包（[bsp_usart.c](../stm32_firmware/bsp_usart.c#L91-L127)）**：`USART1_IRQHandler` 检测帧头 `0xAA 0x55`、帧尾 `0x0D` 及 4 字节负载累加和，解析大端有符号 `vx_mm_s`、`vth_mrad_s` 并置 `g_robot_cmd.updated = 1`。
- **差速逆解与死区补偿（[bsp_motor.c](../stm32_firmware/bsp_motor.c#L12-L131)、[bsp_motor.h](../stm32_firmware/bsp_motor.h)）**：

```c
/* 死区补偿：将 [16..1000] 线性映射到 [320..1000]，过零点存在 ±32% PWM 阶跃 */
static uint16_t apply_deadzone(int16_t abs_pwm)
{
    if (abs_pwm <= 15) return 0;
    if (abs_pwm > MOTOR_PWM_MAX) abs_pwm = MOTOR_PWM_MAX;
    return (uint16_t)(MOTOR_PWM_DEADZONE +
           ((uint32_t)abs_pwm * (MOTOR_PWM_MAX - MOTOR_PWM_DEADZONE)) / MOTOR_PWM_MAX);
}

void Motor_SetVelocity(int16_t vx_mm_s, int16_t vth_mrad_s)
{
    float vx  = (float)vx_mm_s / 1000.0f;
    float vth = (float)vth_mrad_s / 1000.0f;
    float v_left  = vx - (vth * WHEEL_BASE_M * 0.5f);   /* WHEEL_BASE_M = 0.16f */
    float v_right = vx + (vth * WHEEL_BASE_M * 0.5f);
    int16_t pwm_l = (int16_t)((v_left  / MAX_WHEEL_SPEED_MPS) * MOTOR_PWM_MAX); /* 0.50 m/s */
    int16_t pwm_r = (int16_t)((v_right / MAX_WHEEL_SPEED_MPS) * MOTOR_PWM_MAX);
    Motor_SetPWM(pwm_l, pwm_r);
}
```

---

## 第三部分：全过程踩坑与排障实录（14 个问题总览）

### 阶段 A：建图与地图管理

#### 问题 1：`my_map2` 逆时针倾斜约 41.5°、原点跑出图外且走廊大回环重影
- **现象**：建出的 `my_map2` 整体斜了约 `41.5°`，`origin: [-16, -23.9, 0]` 导致 `(0, 0)` 不在图内，大走廊回环拼接也有重影。
- **根因**：`car_bringup.launch.py` 持续运行期间反复启停建图，累计里程计 `/odom` 已跑到 `(4.67, -6.40)` 且带残留偏航角；而 `web_control_node` 切入建图模式前未重置 EKF。此外 [slam_toolbox_params.yaml](../ros2_ws/src/patrol_car_bringup/config/slam_toolbox_params.yaml) 原先 `loop_search_maximum_distance: 3.0` 等回环参数偏保守，难以拉平约 `11m × 12m` 大圈误差。
- **解决方案**：在 `web_control_node.py` 的 `switch_mode('mapping')` 中增加 `reset_odom_pose()` 自动通过 `/set_pose` 重置 EKF；将 `slam_toolbox_params.yaml` 的 `scan_buffer_size` 提至 `20`、`loop_search_maximum_distance` 放宽至 `8.0`（并添加 `loop_search_space_dimension: 8.0`、`link_match_minimum_response_fine: 0.15`）。
- **效果**：新制地图 `my_map3` 墙体方正、大回环闭合整齐。

#### 问题 2：`my_map3` 走廊孤立噪点与墙边毛刺在膨胀后堵路
- **现象**：`my_map3.pgm` 看上去方正，但导航时走廊经常莫名报阻塞、难以规划和调头。
- **根因**：原 `my_map3.pgm`（`320×329`）走廊自由区中混入 **239 个单像素孤立黑点**（≤2 像素共 **295 个**）及墙面毛刺。按 `0.22~0.30 m` 膨胀半径膨胀后，每个噪点都在走廊中变成半径数十厘米的虚拟圆障。
- **解决方案**：先备份原始文件到 `/home/ros2/maps/backup/my_map3_orig.*`，再对 `my_map3.pgm` 做**保墙去噪**（清除 **338 处孤立噪点团块 / 518 像素** 与 **118 处单像素凸起毛刺**，填补 **648 处孔洞**），严格保留 `320×329` 尺寸与 `origin: [-4.94, -10.5, 0]`。
- **效果**：所有墙体保持完整无断裂，既有 `my_map3.waypoints.json` 航点坐标无需重标。

![去噪后的 my_map3 栅格地图](images/my_map3_fitted.png)

#### 问题 3：工作包内找不到 `map` 文件夹 & 是否必须在网页切换导航模式
- **疑问/痛点**：用户检查 `patrol_ws` 代码包时未见地图目录，且不确定是否必须打开网页端才能启动导航。
- **解决说明**：地图刻意与源码包解耦，统一存放于树莓派 `/home/ros2/maps/`（`~/maps/`），防止重新编译覆盖已建地图；导航支持 **网页“有图自动巡航”（拉起 Nav2 + `waypoint_patrol`）** 与 **终端直接执行 `navigation.launch.py`** 两种方式，二选一互斥运行即可。

---

### 阶段 B：RViz2 可视化、QoS 与代价地图

#### 问题 4：RViz2 报 `Frame [map] does not exist` 且 `Fixed Frame` 下拉框里没有 `map`
- **现象**：能看到或看不到地图，但 RViz2 `Global Status: Error` 提示 `map` 坐标系不存在，下拉框只有 `odom / base_footprint / base_link / laser / imu_link`。
- **根因**：两个叠加原因——① 当前仅在默认 `manual` 手动模式，未启动 `amcl` 或 `slam_toolbox`；② 即使启动了 `amcl`，在尚未收到 `/initialpose` 前，AMCL 不会广播 `map -> odom` 的 TF。
- **解决方案**：确认启动 `navigation.launch.py` 后，在 [nav2_params_humble.yaml](../ros2_ws/src/patrol_car_bringup/config/nav2_params_humble.yaml#L42-L47) 中开启 `set_initial_pose: true` 与默认 `(0, 0, 0)` 位姿，让 AMCL 上线即自动发布 `map -> odom`。

#### 问题 5：RViz2 中只看到 `60×60` 局部块、看不到完整地图或实时膨胀地图
- **现象**：用户切回 `/map` 时 RViz2 停在旧的 `60×60` 画面并显示 `Status: Warn`，或者只有黑白静态地图没有彩色膨胀层。
- **根因**：RViz2 曾把唯一的 `Map` 显示项切到了 `/local_costmap/costmap`（`3×3 m` 即 `60×60` 格），切回 `/map` 时未更改 QoS——`map_server` 以 `Transient Local` 发布 `/map`，而 RViz2 默认是 `Volatile`。此外膨胀地图需再添加一个独立的 `Map` 插件。
- **解决方案**：第一个 `Map` 订阅 `/map` 并将 `Durability Policy` 改为 **`Transient Local`**（`Color Scheme: map`）；再通过 `Add -> Map` 增加第二个 `Map`，订阅 **`/global_costmap/costmap`**（`Color Scheme: costmap`）。

#### 问题 6：膨胀地图中小车坐标轴周围出现一圈障碍
- **现象**：走廊白地上在车体附近出现多团粉红/青色膨胀圆斑。
- **根因**：除测试时周边杂物或人腿进入扫描范围外，激光雷达距离小于车体外壳时的近距离杂散回波被 `local_costmap` 标成了障碍，且先前 `ydlidar_x3.yaml` 为 `invalid_range_is_inf: false`、`local_costmap` 缺少 `inf_is_valid: True` 与最小测距过滤。
- **解决方案**：在 [ydlidar_x3.yaml](../ros2_ws/src/patrol_car_bringup/config/ydlidar_x3.yaml#L23) 启用 `invalid_range_is_inf: true`，在 [nav2_params_humble.yaml](../ros2_ws/src/patrol_car_bringup/config/nav2_params_humble.yaml#L186-L191) 设置 `inf_is_valid: True` 与 `obstacle_min_range: 0.18` / `raytrace_min_range: 0.18`。

#### 问题 7：WSL2 RViz2 用 `2D Pose Estimate` 标定初始位置后看不到 AMCL 粒子群
- **现象**：树莓派 `amcl` 已运行且初始化成功，但 WSL2 RViz2 画面上小车周围没有粒子箭头。
- **根因**：**ROS2 Humble** 的 Nav2 已将粒子群从 ROS1/旧版常用的 `PoseArray`（`/particlecloud`）改为专用消息 **`nav2_msgs/msg/ParticleCloud`**，话题名变为 **`/particle_cloud`**，且发布 QoS 为 **`Reliability: BEST_EFFORT, Durability: VOLATILE`**；空白 RViz2 未添加 `ParticleCloud` 插件或选错类型/QoS。
- **解决方案**：直接在 RViz2 中 `Add -> ParticleCloud`，订阅 `/particle_cloud` 并将 `Reliability Policy` 设为 **`Best Effort`**（或直接加载默认视图 `rviz2 -d /opt/ros/humble/share/nav2_bringup/rviz/nav2_default_view.rviz`）。

---

### 阶段 C：4WD 无编码器底盘动力学与转向闭环

#### 问题 8：无法原地调头 → 调大开环力度后转速飙至 `-4.37 rad/s` 激光打滑跑飞
- **现象**：第 1 段直行顺利到达，第 2 段 180° 调头原地卡死 35 秒；调高开环增益（`inplace_turn_gain=2.6`, `min_inplace_vth=2.5`）后虽能调头，但实测角速度峰值飙到 **`-4.37 rad/s`（`-250.2°/s`）**，YDLidar X3（10 Hz）每圈扫出螺旋畸变，激光里程计与地图位置严重偏离。
- **根因**：4WD 滑动转向底盘的静摩擦力对地面材质高度敏感，开环固定 PWM/增益落在“纹丝不动（`1.75~2.2 rad/s`）”与“瞬间转飞（`2.5~4.68 rad/s`）”的极窄窗口之间。
- **解决方案**：在 [stm32_driver_node.py](../ros2_ws/src/patrol_car_bringup/patrol_car_bringup/stm32_driver_node.py#L70-L131) 中引入基于 USB IMU `/imu/data` 陀螺仪 Z 轴 `wz` 的 **`YawRatePID` 前馈 + 抗积分饱和 PI 闭环**：堵转时积分项自动爬坡顶开静摩擦，转动起来后实时回落稳住目标角速度。

#### 问题 9：DWB 控制器 180° 对称震荡 + 树莓派 CPU 飙至 102%
- **现象**：加上转向闭环后仍偶发 180° 调头卡死。
- **根因**：DWB 局部规划器每周期采样 88 条轨迹把树莓派 CPU 顶到 `102%`，拖死 AMCL（TF 队列溢出卡死 32 秒）并触发心跳崩溃；且在目标刚好位于正后方 180° 时，DWB 容易左右对称震荡，无法给 PID 持续输出同一方向的转向指令。
- **解决方案**：将 `controller_server` 切换为 **`RegulatedPurePursuitController`**，启用 `use_rotate_to_heading: true`（偏角 > `0.55 rad` 时输出稳定单向原地旋转对准），同时降低算力消耗。

#### 问题 10：一导航就原地乱转 / 直行时持续拐弯（L298N 硬件接线极性陷阱）
- **现象**：起初一导航就剧烈乱转；对角速度统一取反（`invert_angular_vel=True`）后，原地旋转恢复正常，但**直行或行进微调时小车不断加速拐弯跑偏**。
- **根因（通过多传感器同秒时间戳实锤）**：
  - 原地旋转（`vx=0`，左右轮反向等 PWM）：设正角速度，IMU 实测反方向旋转（13 组样本一致）→ 需取反；
  - 前进转向（`vx > 0`，左右轮同向差速 PWM）：当对其取反后，`target_vth=+0.13` 竟导致 `imu_wz` 一路负反馈/正反馈狂飙到 `-1.3 ~ -2.05 rad/s`；取消行进取反后，`+0.13 -> imu_wz=+0.08` 正常跟踪。
  - **硬件本质**：`L298N` 驱动板上 `ENA/ENB`（PWM 脚）与 `IN1~IN4`（方向脚）其中一组左右交叉，导致原地差速（方向主导）与行进差速（PWM 幅值主导）对正负角速度的物理响应极性相反。
- **解决方案**：在 [stm32_driver_node.py](../ros2_ws/src/patrol_car_bringup/patrol_car_bringup/stm32_driver_node.py#L170-L172) 与 [car_bringup.launch.py](../ros2_ws/src/patrol_car_bringup/launch/car_bringup.launch.py#L71-L78) 中将极性参数彻底拆分为 **`invert_spin_angular_vel: True`**（原地旋转取反）与 **`invert_move_angular_vel: False`**（行进转向不取反）。

#### 问题 11：导航直行/弯道微调时小车前后剧烈抽搐
- **现象**：导航走直线或小弯道时，小车在约 15 cm 范围内前后左右猛烈拉扯，随后报 `Failed to make progress`。
- **根因**：行进微调（`target_vth = ±0.12 ~ ±0.44`）共用了原地旋转的强积分 PID（`ki=5.5, max=5.0`），积分迅速把 `tx_vth` 拉高到 `±3.1 ~ ±4.6 rad/s`。结合 `v_inner = vx - |vth| * 0.08`，当内侧轮目标速度变负时，直接跨过 STM32 `apply_deadzone()` 的 **`±32% PWM` 过零阶跃悬崖**，内侧轮瞬间反转刹车，引发方向震荡抽搐。
- **解决方案**：在 `stm32_driver_node.py` 的 `control_loop` 中为行进工况（`|vx| >= 0.05`）启用独立的温和 PID（`ff=1.2, kp=0.9, ki=1.8`）与动态内轮防反转上限 `no_rev_max = max(0.6, (|vx| - 0.015) / 0.08)`，彻底杜绝行进中内轮跨零反转。

---

### 阶段 D：里程计发散与树莓派 4B 性能/稳定性

#### 问题 12：EKF `/odom` 协方差爆炸飞至 `(-36.7m, -40.9m)`，随后改速度融合又反向飞走
- **现象 A（位置微分模式）**：车静止不动时 `/odom_rf2o` 稳在 `(-0.653, 0.941)`，但 EKF `/odom` 持续发散到 `(-36.699, -40.941)`，位置协方差 `pcov0` 暴涨到 **`8.2e11`**，Nav2 疯狂刷 `Sensor origin is out of map bounds` 与 `Extrapolation Error`。
  - **根因 A**：上游 `rf2o` 发布的 `pose/twist covariance` 全为 `0.0`，且 [ekf.yaml](../ros2_ws/src/patrol_car_bringup/config/ekf.yaml) 对其开启了 `odom0_differential: true`（零协方差+位置微分触发 EKF 数值发散）。
- **现象 B（改为速度融合后反向飞走）**：切换为融合 `/odom_rf2o` 的 `vx, vy` 后，往前推车或转弯时 `/odom` 向后飞走。
  - **根因 B**：上游 `rf2o_ros2_MAPIRlab` 的 `CLaserOdometry2D.cpp` 直接用 `laser` 坐标系下的增量 `acu_trans(0,2) / dt` 作为 `lin_speed`，忽略了本车 YDLidar X3 **180° 反装**的静态 TF。
- **解决方案**：
  1. 在 [ekf.yaml](../ros2_ws/src/patrol_car_bringup/config/ekf.yaml#L16-L25) 改为直接融合车体线速度 `[vx, vy]`（`odom0_differential: false, odom0_relative: false`）；
  2. 修补树莓派 `rf2o` 源码：填充非零对角协方差 + 改为通过 `robot_oldpose_.inverse() * robot_pose_` 计算车体坐标系线速度 + 增加 `dt` 防护与速度限幅。
- **效果**：实测 4 秒静止 `/odom` 漂移收敛到 **1 mm / -0.02°**，导航中里程计全程稳定不再飞走。

#### 问题 13：树莓派 CPU 满载卡顿 + Nav2 `velocity_smoother IS DOWN`（4000 ms 心跳超时）无法移动
- **现象**：CPU 占用曾达 230%（4 核负载 4.20），随后频繁出现 `CRITICAL FAILURE: SERVER velocity_smoother IS DOWN after not receiving a heartbeat for 4000 ms`，整套导航被 `lifecycle_manager` 拉垮重置，小车无法移动。
- **根因**：
  1. 上游 `rf2o` 编译时 `CMAKE_BUILD_TYPE` 为空（相当于 `-O0` 无优化）且每秒打印约 30 行 `RCLCPP_INFO` 日志，单节点吃掉 `41.2%` CPU；
  2. `stm32_driver_node` 与 `usb_imu_node` 后台串口线程以 1 字节超短读取空转（上千次 syscall/s）；
  3. `web_control_node` 无节流处理高频话题并每次重编码 PNG；
  4. 原装 `nav2_bringup` 默认使用单容器 `use_composition=True` 且不会给 `lifecycle_manager` 传 `bond_timeout`，CPU 轻微毛刺即触发 4 秒看门狗强杀。
- **解决方案**：
  1. 将 `rf2o` 以 **`Release`（`-O3`）** 重编并降级刷屏日志（CPU 从 `41.2%` 降至 **`2.9% ~ 3.5%`**）；
  2. 优化串口批量读/清缓冲、Web 回调节流 + 地图 PNG 缓存、EKF 降至 20 Hz；
  3. 对照参考包 `nv2` 重构 [navigation.launch.py](../ros2_ws/src/patrol_car_bringup/launch/navigation.launch.py)，拆分为 **7 个独立进程** 并强设 **`bond_timeout: 0.0`**。
- **效果**：整机最终保持 **`70.5% ~ 73.8%` 空闲 CPU**，节点激活顺滑、再未出现心跳超时掉线。

#### 问题 14：树莓派 0 MB Swap 下多核编译 `rf2o` Release 导致系统 OOM 假死
- **现象**：执行默认 `colcon build` 编译 `-O3` 优化的 Eigen 重模板代码 `rf2o_laser_odometry` 时，4 个 `cc1plus` 并行把 4 GB 内存吃光，因系统 `Swap: 0 MB`，树莓派彻底假死（可 `ping` 通但 SSH 握手超时）。
- **解决方案**：硬重启树莓派后，改用严格单线程命令编译：
  ```bash
  MAKEFLAGS='-j1' CMAKE_BUILD_PARALLEL_LEVEL=1 colcon build --packages-select rf2o_laser_odometry --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release
  ```
- **效果**：`3 分 56 秒` 平稳编完，`CMakeCache.txt` 确认为 `Release`，建立项目“树莓派编 C++ 必加 `-j1`”运维规范。

---

## 第四部分：日常运行、RViz2 配置与维护速查

### 4.1 树莓派标准启动顺序（两个终端）

```bash
# 终端 1：启动底盘驱动、USB IMU、雷达、rf2o、EKF 与 Web（上电保持静止 1~2 秒完成 IMU 零偏校准）
source /opt/ros/humble/setup.bash
source ~/patrol_ws/install/setup.bash
ros2 launch patrol_car_bringup car_bringup.launch.py
```

```bash
# 终端 2：待终端 1 传感稳定后，启动轻量化 7 节点 Nav2 导航
source /opt/ros/humble/setup.bash
source ~/patrol_ws/install/setup.bash
ros2 launch patrol_car_bringup navigation.launch.py map:=/home/ros2/maps/my_map3.yaml
```

### 4.2 WSL2 RViz2 标准检查项

推荐直接用官方导航视图：`rviz2 -d /opt/ros/humble/share/nav2_bringup/rviz/nav2_default_view.rviz`。若手动空白界面配置，需注意：
- `Global Options -> Fixed Frame`：`map`
- `Map (静态底图)`：`Topic = /map`，`Durability Policy = Transient Local`，`Color Scheme = map`
- `Map (实时全局膨胀图)`：`Topic = /global_costmap/costmap`，`Color Scheme = costmap`
- `ParticleCloud (AMCL 粒子群)`：插件类型选 `ParticleCloud`，`Topic = /particle_cloud`，`Reliability Policy = Best Effort`、`Durability Policy = Volatile`
- `LaserScan`：`Topic = /scan`，`Reliability Policy = Best Effort`

### 4.3 开发与同步铁律

1. **保持开源仓库与树莓派部署一致**：同步更新 `ros2_ws/src/patrol_car_bringup` 后在树莓派执行 `colcon build --packages-select patrol_car_bringup --symlink-install`。
2. **禁止在树莓派多线程编 C++**：树莓派无 Swap，编译 `rf2o_laser_odometry` 或其他 Eigen C++ 包必须加 `MAKEFLAGS='-j1' CMAKE_BUILD_PARALLEL_LEVEL=1 --parallel-workers 1`。
3. **修改地图前必备份**：任何批处理/去噪前先拷贝原 `.pgm` / `.yaml` 至 `/home/ros2/maps/backup/`。
