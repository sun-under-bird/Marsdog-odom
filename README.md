# CAPO-Marsdog-Odometry

面向 **Marsdog V1.7** 的 ROS 2 Humble 足式里程计。估计器使用 IMU 姿态、角速度、加速度以及 14 个关节的位置、速度和反馈力矩，输出机身的局部位姿、速度和足端接触诊断。它覆盖 12 个腿关节和 2 个活动腰关节，可为 SLAM 或导航提供局部里程计。算法源自 [CAPO-LeggedRobotOdometry](https://github.com/ShineMinxing/CAPO-LeggedRobotOdometry)。

新机器安装、MuJoCo 仿真复现和 Gazebo 室内导航接入见 [部署手册](DEPLOYMENT.md)。

## 工作原理

```mermaid
flowchart LR
    A["MuJoCo · 实测 URDF 与 SDK 步态策略"] --> B["仿真桥"]
    C["Marsdog · LowState V1 原生 DDS"] --> D["SDK 订阅、有效性检查与时间对齐"]
    B --> E["ROS 2 · IMU 与 14 轴 JointState"]
    D --> E
    E --> F["CAPO · 运动学、接触估计与卡尔曼融合"]
    F --> G["3D / 2D 里程计、TF、接触估计"]
    A --> H["仿真真值 · 轨迹显示与评分"]
    G --> H
```

1. **时间对齐**。仿真桥用同一仿真时间戳发布 IMU 和关节数据。真机桥检查原生 DDS 的有效位、采样时间和时钟间隔，将异步样本插值到同一时刻，再发布 ROS 2 消息。
2. **支撑足观测**。按 URDF 运动链计算足端位姿和雅可比矩阵，评估关节力矩对应的等效足端力和支撑状态。前腿运动链计入腰部偏航与俯仰。估计器补偿机身转动与球形脚掌滚动，并按载荷和速度一致性为各支撑脚加权。
3. **估计机身状态**。卡尔曼滤波器按测量时间间隔预测，将 IMU 与支撑足的位姿、速度观测融合。仿真真值用于场景控制、轨迹显示和评分。

## ROS 2 接口

以下为默认话题。坐标系与主要话题可在配置中调整。

| 话题 | 消息类型 | 用途 |
| --- | --- | --- |
| `/marsdog/imu` | `sensor_msgs/msg/Imu` | 机身轴向的姿态、角速度和加速度 |
| `/marsdog/joint_states` | `sensor_msgs/msg/JointState` | 14 个命名关节的位置、速度和力矩 |
| `/SMX/Odom` | `nav_msgs/msg/Odometry` | 3D 位姿在 `odom`，速度在 `base_link` |
| `/SMX/Odom_2D` | `nav_msgs/msg/Odometry` | 平面位姿在 `odom`，速度在 `base_footprint` |
| `/tf` | `tf2_msgs/msg/TFMessage` | `odom → base_footprint` |
| `/SMX/ContactEstimate` | `std_msgs/msg/Float64MultiArray` | 等效足端力、接触状态和触地概率 |
| `/marsdog/lowstate_status` | `std_msgs/msg/String` | 真机桥的收包、拒收、发布计数及最近错误 |
| `/marsdog/lowstate_raw` | `std_msgs/msg/String` | 可选原始 LowState 记录，含各通道时间戳和有效位 |
| `/sim/ground_truth` | `nav_msgs/msg/Odometry` | MuJoCo 真值，仅在仿真中发布 |

里程计的更新频率由有效且已对齐的输入决定。当前 MuJoCo 直连仿真使用 500 Hz。SDK 仿真发布端的原生 DDS 联调测得约 50 Hz。真机更新率需要在目标板测量。

## 安装与构建

目标环境为 Ubuntu 22.04 和 ROS 2 Humble。仓库自带运行仿真的实测模型、网格、策略和 SDK 运行器。先按部署手册安装系统依赖，再从仓库根目录运行。[部署手册](DEPLOYMENT.md) · [模型和 SDK](assets/README.md)

```bash
git clone https://github.com/sun-under-bird/Marsdog-odom.git &&
cd Marsdog-odom &&
bash scripts/install_marsdog_sim.sh &&
bash scripts/run_marsdog_sim.sh --scenario straight --duration 30
```

用 `bash scripts/run_marsdog_interactive.sh` 启动键盘仿真。W/S 调整前后速度，A/D 转向，空格或 X 停止，Esc 保存退出。[键盘控制](MARSDOG_INTERACTIVE.md)

自动场景包括 `stand`、`straight`、`turn`、`square` 和 `all`。结果默认写到 `.runtime/marsdog/<时间>/<场景>/`，包括输入、轨迹、误差统计、图表和模型快照。[仿真适配](MARSDOG_SIM_ADAPTATION.md)

### Gazebo 步态仿真

安装 Gazebo Fortress、DART 物理插件并完成上述仿真环境安装后，可在桌面终端运行。脚本以 50 Hz 调用原 SDK 策略，用 14 轴力矩驱动实测模型。

```bash
bash scripts/run_marsdog_gazebo.sh --scenario straight --duration 10 --viewer
```

启动器默认将 Gazebo 的 IMU 和 14 轴施加力矩等数据交给 CAPO，以 500 Hz 发布 `/SMX/Odom`、`/SMX/Odom_2D` 和里程计 TF，并保存估计轨迹与真值对比。另有 `stand`、`turn` 和 ROS 2 `/cmd_vel` 模式。[Gazebo 部署与验证](DEPLOYMENT.md#41-gazebo-平地步态)

`--world house` 加载灵猫仿真使用的 TurtleBot3 House 房屋和家具。Marsdog 机身前上方挂载模拟的 D435i RGB-D 相机，提供同步的彩色图、裁剪到 3 m 的深度图、相机内参和光学坐标系 TF，可与 CAPO 里程计一起接入 RGB-D 建图。[家庭场景启动与建图接口](DEPLOYMENT.md#42-家庭场景与建图准备)

家庭场景运行后，可用 `launch/marsdog_house_nav.launch.py` 启动 RTAB-Map 建图或视觉定位，并按需同时启动 Nav2 和 RViz。[RTAB-Map 和 Nav2 启动命令](DEPLOYMENT.md#45-rgb-d-建图和-nav2)

已有 CPU RGB-D 地图时，可以加载灵猫 SCAN 构建，在地图的已观测区域内巡游。[SCAN 探索启动命令](DEPLOYMENT.md#46-cpu-版-scan-空间探索)

### 真机 DDS 接入

目标板为 **RK3588**。在机器人端启动真实 LowState 发布程序，使用原生 DDS 话题 `rt/marsdog/lowstate_v1`、类型 `marsdog::LowStateV1`，默认 DDS 域为 `42`。在目标板的仓库根目录执行以下命令。脚本默认使用仓库内跨架构 SDK，将 `config` 指向已按机器人标定的 YAML。

```bash
sudo apt install libddsc0
bash scripts/setup_marsdog_hardware.sh
bash scripts/run_marsdog_hardware.sh config:=/path/to/marsdog_hardware.yaml
```

以 [真机参数模板](config/marsdog_hardware.yaml) 为起点核对关节映射、编码器零位和轴向、IMU 外参、每轴力矩转换与接触阈值。启动后可通过 `ros2 topic echo /marsdog/lowstate_status`、`ros2 topic hz /SMX/Odom_2D` 和 `ros2 run tf2_ros tf2_echo odom base_footprint` 检查数据链路。CAPO 读取状态并发布里程计，站立和步态由机器人现有控制程序负责。详见 [真机部署与验收](MARSDOG_HARDWARE.md)。

## 验证结果

在实测 URDF 的平地仿真中，机器人完成了边长 10 米、真值累计行程 40.64 米的方形路线。两组估计器使用相同的传感器输入，评分只对齐起始位姿。

| 指标 | 基线 | 优化后 |
| --- | ---: | ---: |
| 全程位置 RMSE | 0.538 m | **0.150 m** |
| 最大位置误差 | 0.817 m | 0.237 m |
| 终点位置误差 | 0.052 m | 0.056 m |
| 水平速度 RMSE | 0.063 m/s | 0.013 m/s |

上述精度对应平地和理想仿真传感器。原生 DDS 到 ROS 2 的链路已用 SDK 仿真发布端在 x86_64 上验证。RK3588 板端联调、真实机器人标定、坡地和台阶评测仍待完成。[完整对比报告](reports/marsdog_optimization/report.md) · [原生 DDS 验证记录](reports/marsdog_hardware/validation.json)

## 目录与测试

| 路径 | 内容 |
| --- | --- |
| `FusionEstimator/`、`fusion_estimator_node.cpp` | C/C++ 融合核心、点足运动学和 ROS 2 节点 |
| `integration/` | SDK 与 URDF 导入、仿真和真机桥接、轨迹评估 |
| `assets/` | Marsdog 实测 URDF、网格和 SDK 运行资产 |
| `config/`、`launch/` | 仿真参数模板、真机标定配置和 DDS 启动文件 |
| `scripts/` | 构建、自动仿真、键盘仿真和真机启动入口 |
| `tests/`、`reports/` | 自动测试、DDS 联调检查和实验结果 |

在开发机安装仿真环境后，从仓库根目录运行单元测试。DDS 联调检查的命令见 [真机部署文档](MARSDOG_HARDWARE.md#开发机重新导出几何--验证)。

```bash
"$HOME/capo_sim_venv/bin/python" -B -m unittest discover -s tests -v
```

模型和算法的细节见 [URDF 验证](MARSDOG_URDF_VALIDATION.md)、[误差诊断](MARSDOG_DIAGNOSIS.md) 和 [融合优化](MARSDOG_OPTIMIZATION.md)。
