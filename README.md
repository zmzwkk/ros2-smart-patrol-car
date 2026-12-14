# ROS2 Smart Patrol Car (`ros2-smart-patrol-car`)

基于 **树莓派 4B（ROS2 Humble）+ STM32F103C6T6 + L298N + YDLidar X3 + Type-C USB IMU** 的四轮差速自主巡检与避障机器人开源工程。在 **无轮式编码器** 的 4WD 滑移转向（Skid-Steer）底盘上，打通了从底层 PWM 电机驱动、串口协议、激光 + IMU 多传感器融合里程计、SLAM 建图、Nav2 轻量化自主导航到 Flask Web 遥控与跨机 RViz2 监控的完整闭环。

---

## 核心特性

- **无编码器速度级 EKF 融合里程计**：由 `YDLidar X3`（`rf2o_laser_odometry`）提供抗打滑平面线速度 `(vx, vy)`，`USB IMU`（开机静止零偏校准 + `imu_filter_madgwick`）提供高频角速度 `vyaw`，经 20 Hz 2D EKF 融合成平滑 `/odom` 与 `odom -> base_footprint`。
- **双模式 IMU 角速度闭环（解决 4WD 滑移卡顿与抽搐）**：在 [stm32_driver_node.py](ros2_ws/src/patrol_car_bringup/patrol_car_bringup/stm32_driver_node.py) 中实现抗积分饱和 `YawRatePID`：原地旋转强力破静摩擦，行进转向切为温和 PI 并通过 `no_rev_max` 限制内侧轮不反转，配合正/转独立极性配置适配 L298N 线序。
- **树莓派 4B 轻量化 7 节点 Nav2 架构**：重构 [navigation.launch.py](ros2_ws/src/patrol_car_bringup/launch/navigation.launch.py)，拆分为 7 个独立核心节点运行并将双 `lifecycle_manager` 的 `bond_timeout` 设为 `0.0` 防心跳误杀；局部控制器选用 **Regulated Pure Pursuit（纯追踪）** 替代高负载 DWB，支持大角度优先原地对齐与前向碰撞检测。
- **可靠上下位机串口协议与双向急停**：`115200 bps` 传输 8 字节大端校验二进制帧，STM32 `USART1` 中断状态机解包，上下位机均配 **500 ms 超时自动停车看门狗**。
- **双端交互控制**：内置零第三方 JS 依赖的 Flask Web 控制台（虚拟摇杆、急停、`manual / mapping / auto_avoid / patrol` 模式互斥切换、实时地图渲染），支持跨机 RViz2 下发初始位姿与目标航点。

---

## 建图效果展示（SLAM Toolbox）

室内走廊大回环实测建图结果如下（分辨率 `0.05 m/pixel`，尺寸 `320×329`，经保墙去噪处理后墙体方正闭合、走廊通畅无噪点）：

![SLAM Toolbox 室内走廊建图效果 (my_map3)](docs/images/my_map3_fitted.png)

仓库内已附带该示例地图的原始 ROS2 栅格图与元数据，可直接用于本地测试与可视化验证：
- 栅格灰度图：[maps/my_map3.pgm](maps/my_map3.pgm)
- 地图元数据：[maps/my_map3.yaml](maps/my_map3.yaml)

---

## 系统端到端架构

```mermaid
flowchart TD
    subgraph UI["1. 交互与可视化层 (RViz2 / Flask Web :5000)"]
        RVIZ["RViz2 (2D Pose Estimate / 2D Goal Pose / ParticleCloud)"]
        WEB["浏览器 Web 控制台 (:5000)"]
    end

    subgraph SENSORS["2. 感知与 EKF 融合层 (car_bringup.launch.py)"]
        LIDAR["YDLidar X3 (/dev/ydlidar, yaw=3.14159)"] --> YDL["ydlidar_ros2_driver_node"]
        YDL -->|"/scan (laser)"| RF2O["rf2o_laser_odometry (车体系线速度)"]
        USBIMU["Type-C USB IMU (/dev/imu_usb)"] --> IMUNODE["usb_imu_node (30Hz, 零偏校准)"]
        IMUNODE -->|"/imu/data_raw"| MADGWICK["imu_filter_madgwick (use_mag=false)"]
        RF2O -->|"/odom_rf2o (vx, vy)"| EKF["ekf_filter_node (20Hz, 2D模式)"]
        MADGWICK -->|"/imu/data (vyaw)"| EKF
        EKF -->|"/odom + TF: odom -> base_footprint"| TF_OUT["REP-105 TF2 坐标树"]
        WEBCTRL["web_control_node (Flask :5000)"] <--> WEB
    end

    subgraph NAV2["3. 定位与自主导航层 (navigation.launch.py, 7节点独立进程)"]
        MAPSRV["map_server"] -->|"/map (Transient Local)"| AMCL["amcl (likelihood_field)"]
        YDL -->|"/scan"| AMCL
        RVIZ -->|"/initialpose"| AMCL
        AMCL -->|"/particle_cloud (Best Effort)"| RVIZ
        AMCL -->|"TF: map -> odom"| TF_OUT

        RVIZ -->|"/goal_pose"| BT["bt_navigator"]
        MAPSRV -->|"/map"| GCOST["global_costmap (static + inflation)"]
        GCOST --> PLANNER["planner_server (NavfnPlanner)"]
        BT <-->|"全局路径 /plan"| PLANNER

        YDL -->|"/scan"| LCOST["local_costmap (3x3m, obstacle + inflation)"]
        LCOST --> CTRL["controller_server (RegulatedPurePursuit)"]
        BT <-->|"局部跟踪"| CTRL
        BT <-->|"脱困恢复 (spin/backup/wait)"| BEHAV["behavior_server"]

        CTRL -->|"/cmd_vel_nav"| SMOOTH["velocity_smoother"]
        SMOOTH -->|"/cmd_vel"| DRIVER
        BEHAV -->|"/cmd_vel"| DRIVER
        WEBCTRL -.->|"遥控/急停 /cmd_vel"| DRIVER
    end

    subgraph ACT["4. 底盘闭环控制与硬件执行层"]
        MADGWICK -->|"/imu/data (wz 闭环反馈)"| DRIVER["stm32_driver_node (20Hz, YawRatePID)"]
        DRIVER -->|"8字节串口帧 0xAA 0x55 ... 0x0D (/dev/stm32_car)"| STM32["STM32F103C6T6 (USART1 中断解包)"]
        STM32 -->|"差速逆解 + 32%死区补偿 (TIM2 9kHz PWM)"| L298N["L298N 驱动板"]
        L298N --> MOTORS["4x 无编码器 TT 直流电机"]
    end
```

---

## 硬件清单与关键接线

| 模块 | 型号 / 规格 | 接口与引脚定义 |
|---|---|---|
| 上位机 | Raspberry Pi 4B (4 GB RAM) | Ubuntu 22.04 + ROS2 Humble |
| 下位机 | STM32F103C6T6 | `PA9 (TX)` / `PA10 (RX)` 接 USB-TTL (`115200 bps`) |
| 电机驱动 | L298N + 4× 无编码器 TT 电机 | `PA1 -> ENA(左)`, `PA0 -> ENB(右)` (`TIM2` 9 kHz PWM); `PB12/PB13` 与 `PB14/PB15` 控方向 |
| 激光雷达 | YDLidar X3 | USB 转串口 `/dev/ydlidar` (`115200 bps`)，物理相对车头 180° 反装 (`yaw = 3.14159`) |
| 惯性单元 | Type-C USB IMU（支持 0x7E 0x23 协议） | USB 转串口 `/dev/imu_usb`（自动探测 `115200 / 9600 / 921600`） |

---

## 仓库目录结构

```text
ros2-smart-patrol-car/
├── README.md
├── LICENSE
├── .gitignore
├── ros2_ws/
│   └── src/
│       └── patrol_car_bringup/          # ROS2 Humble 核心功能包
│           ├── config/                  # EKF / Madgwick / YDLidar / SLAM / Nav2 参数
│           ├── launch/                  # 底盘启动、Nav2 轻量化导航、SLAM 建图、Gazebo 仿真
│           ├── patrol_car_bringup/      # STM32 闭环驱动、USB IMU、避障、航点巡检、Flask Web 节点
│           ├── urdf/                    # Xacro 机器人模型描述
│           ├── web/                     # Flask Web 单页控制台前端
│           └── worlds/                  # Gazebo 测试场景
├── stm32_firmware/                      # STM32F103C6T6 C 语言固件源码 (Motor / USART / MPU6050 / Main)
├── udev/
│   └── 99-patrol-car.rules              # 固定 /dev/ydlidar /dev/stm32_car /dev/imu_usb 别名规则
├── maps/
│   ├── my_map3.pgm                      # 实车 SLAM Toolbox 建图示例 (320x329 去噪栅格图)
│   └── my_map3.yaml                     # 地图元数据 (resolution: 0.05m)
└── docs/
    ├── images/
    │   └── my_map3_fitted.png           # 建图效果 PNG 预览图
    ├── architecture_and_troubleshooting.md  # 核心链路、关键源码讲解与实车排障全记录
    └── flowchart_walkthrough.md             # 按流程图逐节点拆解与端到端时序图
```

---

## 快速上手（树莓派 4B + ROS2 Humble）

### 1. 安装依赖与第三方驱动

```bash
sudo apt update
sudo apt install -y \
  ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-slam-toolbox ros-humble-robot-localization \
  ros-humble-imu-filter-madgwick \
  python3-serial python3-flask
```

另外需在工作空间自行拉取并编译两个第三方底层依赖包：
- `ydlidar_ros2_driver`（配合 `YDLidar-SDK`）
- `rf2o_laser_odometry`（`rf2o_ros2_MAPIRlab`）

> **树莓派 4B（0 MB Swap）编译提示**：如果系统未开启 Swap 分区，编译 C++ Eigen 模板重包（如 `rf2o_laser_odometry`）开启 `-O3` 时**务必单线程编译**，防止内存耗尽系统卡死；同时强烈建议对 `rf2o_laser_odometry` 补充车体系增量速度计算（适配 180° 反装雷达）与非零对角协方差（详情见 [排障文档](docs/architecture_and_troubleshooting.md)）：
> ```bash
> MAKEFLAGS='-j1' CMAKE_BUILD_PARALLEL_LEVEL=1 colcon build \
>   --packages-select rf2o_laser_odometry --parallel-workers 1 \
>   --cmake-args -DCMAKE_BUILD_TYPE=Release
> ```

### 2. 配置 `udev` 固定多路串口

参考 [udev/99-patrol-car.rules](udev/99-patrol-car.rules)，先插上设备用 `lsusb` 与 `udevadm info` 核对 VID/PID 或 USB 物理口 `KERNELS`，然后部署规则：

```bash
sudo cp udev/99-patrol-car.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
ls -l /dev/ydlidar /dev/stm32_car /dev/imu_usb
```

### 3. 编译本仓库功能包

```bash
mkdir -p ~/patrol_ws/src
cp -r ros2_ws/src/patrol_car_bringup ~/patrol_ws/src/
cd ~/patrol_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select patrol_car_bringup --symlink-install
```

### 4. 运行底盘与导航

- **终端 1（底盘驱动、传感器融合与 Web 服务）**：启动时保持小车静止 1~2 秒完成 IMU 零偏校准。
  ```bash
  source /opt/ros/humble/setup.bash
  source ~/patrol_ws/install/setup.bash
  ros2 launch patrol_car_bringup car_bringup.launch.py
  ```
- **Web 控制台**：浏览器打开 `http://<树莓派IP>:5000`，可直接遥操作控制，或一键切换建图模式并将地图保存至 `~/maps/`。
- **终端 2（Nav2 自主导航）**：
  ```bash
  source /opt/ros/humble/setup.bash
  source ~/patrol_ws/install/setup.bash
  ros2 launch patrol_car_bringup navigation.launch.py map:=~/maps/my_map3.yaml
  ```
- **PC / WSL2 RViz2 监控与指点导航**：
  ```bash
  rviz2 -d /opt/ros/humble/share/nav2_bringup/rviz/nav2_default_view.rviz
  ```
  *(注意：ROS2 Humble 中 `/map` 使用 `Transient Local`，`/particle_cloud` 为 `nav2_msgs/msg/ParticleCloud` 且 QoS 为 `Best Effort`。)*

---

## 上下位机串口通信协议（8 字节控制帧）

树莓派以 `20 Hz` 向 `/dev/stm32_car`（`115200, 8N1`）定频发送大端定点数帧，上下位机均设 `500 ms` 超时停车保护：

| 字节序 | 字段 | 说明 |
|---|---|---|
| `Byte 0` | `0xAA` | 帧头 1 |
| `Byte 1` | `0x55` | 帧头 2 |
| `Byte 2..3` | `vx_mm` (`int16`, 大端) | 目标线速度（单位 `mm/s`，如 `0.26 m/s` → `260`） |
| `Byte 4..5` | `vth_mrad` (`int16`, 大端) | 目标角速度（单位 `mrad/s`，如 `0.75 rad/s` → `750`） |
| `Byte 6` | `checksum` (`uint8`) | `sum(Byte 2 .. Byte 5) & 0xFF` |
| `Byte 7` | `0x0D` | 帧尾 |

---

## 深入文档

- [核心代码链路、参数解析与实车排障全记录](docs/architecture_and_troubleshooting.md)
- [按流程图逐节点讲解与端到端时序图](docs/flowchart_walkthrough.md)

## License

本项目采用 [MIT License](LICENSE) 开源。
