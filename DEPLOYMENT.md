# Marsdog CAPO 部署手册

本手册面向 Ubuntu 22.04、ROS 2 Humble 和系统 Python 3.10。第 1 至第 3 节可在另一台机器复现已验证的 MuJoCo 仿真。第 4 节包含 Gazebo 平地步态、TurtleBot3 House 家庭场景、CAPO 里程计和室内导航接入步骤。项目结构见 [README](README.md)，实机板端部署见 [Marsdog 真机接入](MARSDOG_HARDWARE.md)。

## 1. 克隆项目

```bash
git clone https://github.com/sun-under-bird/Marsdog-odom.git &&
cd Marsdog-odom
```

如果 Git 报 `HTTP/2 stream ... was not closed cleanly`，用 HTTP/1.1 浅克隆重试。该设置仅用于这条命令。

```bash
git -c http.version=HTTP/1.1 clone --depth 1 https://github.com/sun-under-bird/Marsdog-odom.git &&
cd Marsdog-odom
```

如果 Git 下载仍失败，可下载 GitHub 源码包，解压后从 `Marsdog-odom-main/` 继续第 2 节。

```bash
curl -fL --http1.1 --retry 3 \
  https://codeload.github.com/sun-under-bird/Marsdog-odom/tar.gz/refs/heads/main \
  -o Marsdog-odom.tar.gz &&
tar -xzf Marsdog-odom.tar.gz &&
cd Marsdog-odom-main
```

Git 和源码包均包含仿真所用的 Marsdog V1.7 实测 `quadruped.urdf`、配套网格、MuJoCo 场景、ONNX 策略和运行器。脚本默认从仓库的 `assets/` 读取它们，也可通过 `MARSDOG_SDK`、`MARSDOG_URDF` 或仿真的 `--sdk`、`--urdf` 指定其他版本。[资产说明](assets/README.md)

## 2. 安装依赖并构建

先安装 ROS 2 Humble。图形仿真和 RViz 开发机可以安装官方指南中的 `ros-humble-desktop`。按 ROS 2 的指南配置 apt 源，再从仓库根目录运行下面的命令。[ROS 2 Humble 安装指南](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)

```bash
sudo apt update
sudo apt install build-essential cmake python3-colcon-common-extensions \
  python3-rosdep python3-venv python3-tk libgl1 libglfw3

source /opt/ros/humble/setup.bash
```

新机器第一次使用 rosdep 时运行一次 `sudo rosdep init`，然后以普通用户执行：

```bash
rosdep update
rosdep install --from-paths . --ignore-src -r -y --rosdistro humble

bash scripts/install_marsdog_sim.sh
source "${CAPO_MARSDOG_WS:-$HOME/capo_marsdog_ws}/install/setup.bash"
ros2 pkg executables fusion_estimator
```

安装脚本创建 Python 虚拟环境、安装依赖及构建 ROS 2 包。默认路径为 `~/capo_sim_venv` 和 `~/capo_marsdog_ws`，可通过 `CAPO_SIM_VENV` 和 `CAPO_MARSDOG_WS` 覆盖。虚拟环境通过 `--system-site-packages` 和 ROS setup 脚本使用 Humble 的 `rclpy`。

## 3. 验证 MuJoCo 仿真

从仓库根目录先跑无窗口直行。评测 3 秒，前面还有 4 秒预热。

```bash
CAPO_SMOKE_ROOT="$(mktemp -d "$HOME/marsdog-smoke.XXXXXX")"
bash scripts/run_marsdog_sim.sh --scenario straight --duration 3 --output "$CAPO_SMOKE_ROOT"
cat "$CAPO_SMOKE_ROOT/straight/summary.json"
```

检查 `completed` 为 `true`，默认 500 Hz 模型记录 3500 帧。输出目录中的 `capo.log` 记录节点日志，`inputs.csv` 保存 IMU 和关节输入，`samples.csv` 保存估计轨迹与仿真真值，`config.yaml` 保存这次运行的完整估计器参数。保留该 YAML，后续可用它单独启动 CAPO。

有桌面环境时可启用键盘控制，松开按键后目标速度保持，空格或 X 停止，Esc 保存退出。[完整键盘操作](MARSDOG_INTERACTIVE.md)

```bash
bash scripts/run_marsdog_interactive.sh
```

另开终端观测运行中的仿真。当前仿真默认使用域 `72` 和同机 ROS 2 通信。有多个实例时，为各实例设不同的 `CAPO_MARSDOG_DOMAIN_ID`，观测端使用对应的 `ROS_DOMAIN_ID`。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=72
export ROS_LOCALHOST_ONLY=1
ros2 topic hz /SMX/Odom_2D
```

`ros2 topic hz` 按实际经过的时间测量。需要观测约 500 Hz 的实时发布速率时，给仿真加 `--realtime`，并检查设备是否跑到实时速度。模型、场景和精度复现见 [仿真适配文档](MARSDOG_SIM_ADAPTATION.md)。

## 4. 接入 Gazebo 室内导航

### 4.1 Gazebo 平地步态

在 Ubuntu 22.04 / Humble 上完成第 2 节后，安装 Gazebo Fortress 和 DART 物理插件。[Gazebo Fortress 与 ROS 2 安装说明](https://gazebosim.org/docs/fortress/ros_installation/)

```bash
sudo apt install ignition-fortress libignition-physics5-dartsim libqt5svg5
bash scripts/run_marsdog_gazebo.sh --scenario straight --duration 10 --viewer
```

`--viewer` 在桌面会话中打开 Gazebo 窗口，目标实时因子为 1.0。去掉它可在 SSH 终端运行无窗口验证。默认预热 4 秒后执行指定场景。支持 `--scenario stand`、`--scenario straight --vx 0.25` 和 `--scenario turn --wz 0.3`。

启动器将仓库实测 URDF 转成 SDF，保留关节轴向、惯量、碰撞形状与网格。Gazebo 以 0.5 ms 计算连杆动力学和接触，系统插件每个物理步施加限幅后的 PD 力矩。50 Hz 策略、策略输入顺序和两个腰轴目标生成沿用 SDK。输出在 `.runtime/marsdog_gazebo/`，包含 `summary.json`、50 Hz 的 `trajectory.csv` 和 Gazebo 日志。其中位置和航向来自仿真真值。

Gazebo 在物理步完成后，以 500 Hz 同步采集 IMU、关节角度、角速度和施加在 14 轴上的限幅力矩。IMU 的比力由安装点的世界系速度差分、重力和姿态计算。CAPO 依据 IMU、支撑足运动学和力矩估计融合机身运动，并发布 `/SMX/Odom`、`/SMX/Odom_2D`、`odom → base_footprint` TF 和 `/SMX/ContactEstimate`。Gazebo 真值用于 `/sim/ground_truth` 与误差评估。每个场景额外保存 `inputs.csv`、`odometry.csv` 和 `comparison.png`，`summary.json` 内含匹配帧数和误差。需要单独验证步态时可加 `--gait-only`。

启动器先把步态目标回送给 Gazebo，再将刚采集的状态交给 CAPO。这样物理步进与里程计处理可以重叠，CAPO 的 500 Hz 输入仍按时间戳逐帧匹配输出。

在 `elephant` 的 Gazebo Fortress 6.18 上，以下结果只对齐了评测起点的平面位姿。500 Hz 输入均匹配到带同一时间戳的 2D、3D 里程计、TF 和接触估计，帧数含 4 秒预热。

| 场景 | 匹配帧数 | 真值累计行程 | CAPO 平面 RMSE | 终点误差 |
| --- | ---: | ---: | ---: | ---: |
| 直行 3 秒 | 3,500 | 0.629 m | 0.13 cm | 0.34 cm |
| 直行 20 秒 | 12,000 | 4.842 m | 1.44 cm | 2.49 cm |
| 转向 8 秒 | 6,000 | 0.339 m | 1.58 cm | 2.69 cm |

静立 8 秒的真值净位移小于 1 mm。转向 8 秒约 125°。20 秒直行的侧向偏移约 0.79 m，来自开环步态本身。误差统计使用理想仿真传感器。

仿真运行时可在另一个终端查看里程计。默认 ROS 域为 74，若启动时指定了域，观测端也要使用该域。

```bash
source /opt/ros/humble/setup.bash
ROS_DOMAIN_ID=74 ROS_LOCALHOST_ONLY=1 ros2 topic echo --once /SMX/Odom_2D
```

ROS 2 外部速度控制使用 `geometry_msgs/msg/Twist` 的 `linear.x` 和 `angular.z`。指令按 SDK 范围限幅，超过 0.5 秒未更新时指令回零。以下命令分别在两个终端运行，使用同一隔离域做仿真验证。

```bash
ROS_DOMAIN_ID=178 ROS_LOCALHOST_ONLY=1 \
  bash scripts/run_marsdog_gazebo.sh --scenario cmd_vel --duration 20 --viewer
```

```bash
source /opt/ros/humble/setup.bash
ROS_DOMAIN_ID=178 ROS_LOCALHOST_ONLY=1 \
  ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.22}}'
```

### 4.2 家庭场景与建图准备

`--world house` 加载灵猫室内仿真使用的 TurtleBot3 House，沿用原房屋、家具和 `(-3.8, 3.6, 0)` 平面出生位姿。Gazebo Fortress 使用适配后的材质，模型和碰撞几何随仓库安装。[素材来源与许可证](assets/README.md)

```bash
sudo apt install ros-humble-ros-gz-bridge
bash scripts/run_marsdog_gazebo.sh --world house --scenario cmd_vel --duration 600 --viewer
```

在 SSH 无桌面会话中去掉 `--viewer`，Gazebo 仍使用 OGRE2 的无窗口渲染发布相机图像。`--duration` 是预热后的仿真时长，运行中会持续保存 500 Hz 的采样数据。默认预热 4 秒，随后接受 ROS `/cmd_vel`。在另一个终端确认相机和 TF 后，可发送一段低速指令。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=74 ROS_LOCALHOST_ONLY=1
ros2 topic echo --once /camera/depth_image --field header
ros2 topic echo --once /camera/camera_info
ros2 run tf2_ros tf2_echo odom camera_optical_frame --ros-args -p use_sim_time:=true
```

```bash
ROS_DOMAIN_ID=74 ROS_LOCALHOST_ONLY=1 \
  ros2 topic pub -r 10 --times 30 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.20}}'
```

前向相机位于 `base_link` 前方 0.15 m、上方 0.26 m。Gazebo Fortress 按公开的 RealSense D435i VGA 彩色标定样例取约 612.4 像素的焦距和约 55° 的水平视场，用居中的针孔投影渲染彩色图和对齐深度图。两路图像均为 640×480、15 fps。D435i 在此分辨率的最近深度按数据表取 0.175 m，深度上限设为 3 m，超过 3 m 的像素发布为 `+Inf`。彩色图的渲染远裁剪面为 8 m。三路 ROS 话题共用仿真采样时间戳和 `camera_optical_frame`。[D435i VGA 彩色标定样例](https://github.com/realsenseai/librealsense/issues/4050#issuecomment-495111960) · [D400 系列数据表 §4.6](https://dev.realsenseai.com/docs/realsense-stereo-series-product-family-datasheet/)

| ROS 2 话题 | 数据 |
| --- | --- |
| `/camera/image` | 彩色图，`sensor_msgs/msg/Image`，`rgb8` |
| `/camera/depth_image` | 对齐到彩色图的深度图，`sensor_msgs/msg/Image`，`32FC1`，单位 m |
| `/camera/camera_info` | 相机内参，`sensor_msgs/msg/CameraInfo` |

家庭场景同时发布 `/clock`、`/SMX/Odom_2D` 和 `odom → base_footprint → base_link → camera_link → camera_optical_frame`。动态机身 TF 由同一时刻的 CAPO 2D、3D 里程计计算。Gazebo 真值供误差评估。后续建图参数见 [RGB-D 建图和 Nav2](#45-rgb-d-建图和-nav2)。

相机的 15 fps 按仿真时间计，实际接收速率随 Gazebo 的实时因子变化。相机话题使用 Reliable QoS 订阅。在 `elephant` 上，Gazebo OGRE2 使用 NVIDIA GeForce RTX 5070 Ti 渲染，DART 物理、ONNX 步态策略和 CAPO 里程计运行在 CPU 上。

在 `elephant` 上，无窗口直行与转弯测试的实时因子为 0.999，桌面和无窗口测试的图像实际接收均约 15.1 fps。两种模式分别验证了 371 和 220 组同步图像、内参及图像时间戳处的相机 TF，有效深度最大值均为 3.00 m。平地固定直行对照中，改变处理顺序前后的传感器、真值轨迹和 CAPO 里程计 CSV 逐字节一致。

```mermaid
flowchart LR
    World["Gazebo 室内世界与 Marsdog"] --> Align["IMU 与 14 轴状态对齐"]
    Align --> CAPO["CAPO"]
    CAPO -->|"里程计 TF"| SLAM["RTAB-Map"]
    CAPO -->|"里程计 / TF"| Nav["Nav2"]
    World -->|"彩色图、深度图、相机内参"| SLAM
    World -->|"深度图和内参"| Cloud["深度转点云"]
    Cloud -->|"障碍点云"| Nav
    SLAM -->|"map / TF"| Nav
    Nav -->|"/cmd_vel"| Policy["Marsdog 步态控制器"]
    Policy -->|"14 轴驱动"| World
```

### 4.3 外部 Gazebo 世界的传感器桥接

本仓库启动器已发布 `/clock`、`/marsdog/imu` 和 `/marsdog/joint_states`，家庭场景会自动桥接相机图像和内参。独立运行其他 Gazebo 世界时，可用下面的 Fortress 桥接示例，并按 `ign topic -l` 的输出替换 `gz_topic_name`。[Humble ros_gz_bridge 的类型和配置](https://github.com/gazebosim/ros_gz/tree/humble/ros_gz_bridge)

```yaml
- ros_topic_name: /clock
  gz_topic_name: /clock
  ros_type_name: rosgraph_msgs/msg/Clock
  gz_type_name: ignition.msgs.Clock
  direction: GZ_TO_ROS
- ros_topic_name: /camera/image
  gz_topic_name: /camera/image
  ros_type_name: sensor_msgs/msg/Image
  gz_type_name: ignition.msgs.Image
  direction: GZ_TO_ROS
- ros_topic_name: /camera/depth_image
  gz_topic_name: /camera/depth_image
  ros_type_name: sensor_msgs/msg/Image
  gz_type_name: ignition.msgs.Image
  direction: GZ_TO_ROS
- ros_topic_name: /camera/camera_info
  gz_topic_name: /camera/camera_info
  ros_type_name: sensor_msgs/msg/CameraInfo
  gz_type_name: ignition.msgs.CameraInfo
  direction: GZ_TO_ROS
- ros_topic_name: /gazebo/imu_raw
  gz_topic_name: /imu
  ros_type_name: sensor_msgs/msg/Imu
  gz_type_name: ignition.msgs.IMU
  direction: GZ_TO_ROS
```

把上面内容保存为 `gazebo_bridge.yaml`。如果 Gazebo 时钟发布在 `/world/<世界名>/clock`，把第一项的 `gz_topic_name` 改为该路径，ROS 输出仍用 `/clock`。Gazebo、CAPO、状态发布器、SLAM 和 Nav2 使用同一个 ROS 域。参与 TF 和导航的节点使用 `use_sim_time:=true`。

```bash
ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:="$PWD/gazebo_bridge.yaml"
```

传感器适配须满足以下契约。

| ROS 2 输入 | CAPO 需要的数据 |
| --- | --- |
| `/marsdog/imu` | `sensor_msgs/msg/Imu`。提供单位姿态四元数、机身轴向角速度和加速度计比力，单位分别为 rad/s、m/s²。机器人水平静止时，机身 z 轴读数应约为 +9.81 m/s²。按 Gazebo IMU 安装姿态转换；保留模型中的实际 IMU 位置供 CAPO 补偿。 |
| `/marsdog/joint_states` | `sensor_msgs/msg/JointState`。每帧带齐 14 个与 YAML 对应的关节名和有限的 `position`、`velocity`、`effort`，单位分别为 rad、rad/s、N·m。需检查驱动或 Gazebo 发布器给出的力矩语义，使用执行器施加的关节力矩。 |
| 两路估计输入 | `header.stamp` 必须是同一物理采样时刻、按仿真时间递增，默认同步开启。跨频率时按源时间对齐后发布，避免用消息到达时间代替采样时间。CAPO 的两路订阅要求 Reliable QoS。 |

先用一帧已知姿态和控制力矩检查惯例。Gazebo 的关节传递载荷、地面接触力，以及空或全零的 effort 数组均无法直接用于这条力矩估计链。仿真时间归零后重新启动估计器和导航节点，以重置时间戳和滤波状态。

### 4.4 为外部传感器单独启动 CAPO

复用第 3 节输出的完整 `config.yaml`，其中含四条运动链、关节映射、质量、脚掌半径和 IMU 外参。使用这个配置的前提是 Gazebo 的机械模型与导出该配置的模型一致。若修改关节几何、外参、质量或足端尺寸，先更新对应参数。

在已加载 ROS 和构建工作区的终端执行。当前目录中的模板 `config/marsdog_sim.yaml` 由 MuJoCo 启动器补全几何参数，独立运行时直接用本次导出的 YAML。

```bash
export CAPO_GAZEBO_PARAMS="$CAPO_SMOKE_ROOT/straight/config.yaml"
ros2 run fusion_estimator fusion_estimator_node \
  --ros-args --params-file "$CAPO_GAZEBO_PARAMS" -p use_sim_time:=true
```

Gazebo 适配器开始发布后，先确认 `/clock`、`/marsdog/imu`、`/marsdog/joint_states` 和 `/SMX/Odom_2D` 均可订阅。没有里程计时，优先用 `ros2 topic info -v` 核对 QoS，再检查两个输入的时间戳、姿态四元数和 14 轴 effort。

### 4.5 RGB-D 建图和 Nav2

| TF | 发布方 |
| --- | --- |
| `map → odom` | 由 RGB-D SLAM 发布。 |
| `odom → base_footprint` | CAPO 的平面里程计发布。 |
| `base_footprint → base_link` | 家庭场景由 Gazebo ROS 适配器从同一时间戳的 CAPO 2D、3D 里程计计算，包含机身高度、横滚和俯仰。 |
| `base_link → camera_link → camera_optical_frame` | 家庭场景由 Gazebo ROS 适配器发布固定相机外参。光学坐标系的 +X 向右、+Y 向下、+Z 向前。 |

确认 `odom → camera_optical_frame` 在图像时间戳处可查询。后续用 RTAB-Map 建图时，从 CAPO TF 读取里程计，用同一时间戳的彩色图、深度图和内参建图。[RTAB-Map ROS 2](https://github.com/introlab/rtabmap_ros)

```bash
sudo apt install ros-humble-rtabmap-ros
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=74 ROS_LOCALHOST_ONLY=1
ros2 launch rtabmap_launch rtabmap.launch.py use_sim_time:=true \
  frame_id:=base_footprint odom_frame_id:=odom visual_odometry:=false \
  rgb_topic:=/camera/image depth_topic:=/camera/depth_image \
  camera_info_topic:=/camera/camera_info approx_sync:=false rtabmap_viz:=false \
  qos_image:=1 qos_camera_info:=1
```

联调 Nav2 时，从 Humble 自带配置复制一份参数文件。

```bash
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup
mkdir -p "$HOME/marsdog_nav"
cp "$(ros2 pkg prefix --share nav2_bringup)/params/nav2_params.yaml" \
  "$HOME/marsdog_nav/nav2.yaml"
```

- Nav2 的 `bt_navigator`、`local_costmap`、`global_costmap`、`behavior_server` 中的 `robot_base_frame` 设为 `base_footprint`。把 `bt_navigator`、`controller_server` 和 `velocity_smoother` 的 `odom_topic` 设为 `/SMX/Odom_2D`。
- 让体素层的障碍源订阅由深度图和相机内参生成的 `sensor_msgs/msg/PointCloud2`。地图与 `map → odom` 由 RGB-D SLAM 提供。已有地图可配合保存的 RTAB-Map 数据库做视觉定位。
- 两张代价地图使用 Marsdog 实际占地轮廓 `footprint`，覆盖正常步态时机身和四足外缘。DWB 和速度平滑器的横向速度设为零，限制 `linear.x` 和 `angular.z` 在 SDK 策略范围内，分别为 −0.30～0.40 m/s 和 ±0.60 rad/s。步态控制器在同一个 `/cmd_vel` 接口上处理限幅及指令超时回零。

建图、导航和 RViz 分别在不同终端启动。第一次可先手动控制机器人走一圈，确认地图与实际墙面重合、代价地图能看到障碍，再在 RViz 发导航目标。[Nav2 Bringup](https://docs.ros.org/en/humble/p/nav2_bringup/)

```bash
ros2 launch nav2_bringup navigation_launch.py \
  use_sim_time:=true params_file:="$HOME/marsdog_nav/nav2.yaml"

ros2 run rviz2 rviz2 -d "$(ros2 pkg prefix --share nav2_bringup)/rviz/nav2_default_view.rviz" \
  --ros-args -p use_sim_time:=true
```

保存二维栅格地图时，在同一个 ROS 域执行。

```bash
ros2 run nav2_map_server map_saver_cli -f "$HOME/marsdog_nav/indoor" \
  --ros-args -p use_sim_time:=true
```

验收顺序为静立与低速直行、原地转向、CAPO 与相机的时间戳和 TF、RGB-D 建图、最后执行一次含转弯和绕障的目标点导航。分别记录里程计漂移、到点误差与控制是否超时，Gazebo 真值用于评分。
