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

ROS 2 外部速度控制使用 `geometry_msgs/msg/Twist` 的 `linear.x` 和 `angular.z`。平地场景按 SDK 范围限幅，超过 0.5 秒未更新时指令回零。以下命令分别在两个终端运行，使用同一隔离域做仿真验证。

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

`--world house` 加载灵猫室内仿真使用的 TurtleBot3 House，沿用原房屋、家具和 `(-3.8, 3.6, 0)` 平面出生位姿。墙面使用两种砖纹和两种壁纸，地面使用带木纹与接缝的橡木贴图，为 D435i 提供视觉特征。模型、碰撞几何和纹理随仓库安装。[素材来源与许可证](assets/README.md)

```bash
sudo apt install ros-humble-ros-gz-bridge
bash scripts/run_marsdog_gazebo.sh --world house --scenario cmd_vel --duration 600 --viewer
```

在 SSH 无桌面会话中去掉 `--viewer`，Gazebo 仍使用 OGRE2 的无窗口渲染发布相机图像。`--duration` 是预热后的仿真时长，运行中会持续保存 500 Hz 的采样数据。默认预热 4 秒，随后接受 ROS `/cmd_vel`。家庭场景从 `config/marsdog_house_velocity.json` 读取线速度 ±0.30 m/s 和角速度 ±0.80 rad/s 的指令范围。在另一个终端确认相机和 TF 后，可发送一段低速指令。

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

启动文件沿用参考项目的建图、数据库定位和可选 Nav2 结构。RTAB-Map 从 CAPO TF 读取里程计，用同一时间戳的彩色图、深度图和内参建图，并发布 `/map`。Nav2 的局部体素层使用从 D435i 深度图投影的 `/marsdog/depth_points`，全局代价地图订阅栅格地图。Marsdog 的导航配置采用 NavFn 和 Regulated Pure Pursuit，足迹、线速度和角速度按仿真机身与步态配置。[参考启动文件](https://github.com/sun-under-bird/robot_ws/blob/ee500a1d6de57a652c3470869de1dd53b58fd7d2/slam_ws/src/robot_slam_bringup/launch/nav.launch.py)

首次安装依赖，然后在第一个终端启动仿真。

```bash
sudo apt install --no-install-recommends ros-humble-rtabmap-slam \
  ros-humble-nav2-bringup ros-humble-rviz2 ros-humble-teleop-twist-keyboard

cd ~/Marsdog-odom
ROS_DOMAIN_ID=74 ROS_LOCALHOST_ONLY=1 \
  bash scripts/run_marsdog_gazebo.sh --world house --scenario cmd_vel --duration 600 --viewer
```

第二个终端启动建图、导航和 RViz。切换到带纹理的场景后，指定一个新数据库，基于新外观重新采集地图。仅建图可省略 `use_nav2:=true`。无桌面运行时可省略 `use_rviz:=true`。

```bash
cd ~/Marsdog-odom
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=74 ROS_LOCALHOST_ONLY=1
ros2 launch "$PWD/launch/marsdog_house_nav.launch.py" \
  database_path:="$HOME/marsdog_maps/house_textured.db" use_nav2:=true use_rviz:=true
```

第三个终端用键盘低速建图。持续按住 `i` 前进，`,` 后退，`j` 左转，`l` 右转，`k` 停止。确认 RViz 中的地图覆盖预定路线后，退出键盘节点，再用 **2D Goal Pose** 向已观测的空地发送目标。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=74 ROS_LOCALHOST_ONLY=1
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -p speed:=0.20 -p turn:=0.30
```

RTAB-Map 正常退出时保存数据库。需要导出二维栅格时，在建图进程运行期间另开终端。数据库保存着视觉定位需要的特征和位姿图。

```bash
source /opt/ros/humble/setup.bash
ROS_DOMAIN_ID=74 ROS_LOCALHOST_ONLY=1 \
  ros2 run nav2_map_server map_saver_cli -f "$HOME/marsdog_maps/house_textured" \
  --ros-args -p use_sim_time:=true -p map_subscribe_transient_local:=true
```

重启同一家庭场景后，可用已有数据库启动定位和导航。定位从地图原点初始化，适合在默认出生点开始的地图。也可在 RViz 用 **2D Pose Estimate** 设置初始位姿。

```bash
cd ~/Marsdog-odom
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=74 ROS_LOCALHOST_ONLY=1
ros2 launch "$PWD/launch/marsdog_house_nav.launch.py" \
  database_path:="$HOME/marsdog_maps/house_textured.db" localization:=true use_nav2:=true use_rviz:=true
```

在 `elephant` 上进行了局部室内测试。RTAB-Map 导出了 155×116、0.05 m/格的地图。在线建图与从默认出生点读取数据库后，Nav2 均完成了约 0.9 m 的带转向目标，地图坐标下的终点误差分别约为 8 cm 和 9 cm。局部地图测试中，部分低纹理视角的视觉回环因特征不足被拒绝。

加入墙面和地面纹理后，在同一条原地旋转轨迹上对比两种材质。每轮抽取 29 组同步图像，有效深度区域内的 GFTT 角点数中位数从 48 上升到检测器设定的 600 点上限，RTAB-Map 的视觉回环从 0 次增加到 6 次。两轮的传感器、真值轨迹和 CAPO 里程计 CSV 逐字节一致。带纹理场景的 Nav2 短程导航复测成功，地图坐标下的终点误差约为 9 cm。

### 4.6 CPU 版 SCAN 空间探索

此入口复用灵猫的 SCAN 局部规划器和速度控制器，支持空间巡游和固定点移动。RTAB-Map 在 CPU 上处理 Gazebo 的 D435i RGB-D，SCAN 用同一份深度图和 CAPO 三维里程计 `/SMX/Odom` 生成局部轨迹。跨房间的全局路径规划使用第 4.5 节的 Nav2。Gazebo 的图像渲染使用 OGRE2。

在已安装第 4.1、4.5 节依赖的仿真主机上，准备灵猫 `orin/lingmao-runtime` 的独立 Git 克隆。本次测试的源码提交是 `0bbf1c263dc5a69a2bf793d9084aeeccd6c44a09`。从 Marsdog 项目根目录构建所需 ROS 包。

~~~bash
sudo apt install libeigen3-dev libpcl-dev libopencv-dev \
  ros-humble-cv-bridge ros-humble-pcl-conversions ros-humble-tf2-geometry-msgs python3-opencv
bash scripts/setup_marsdog_scan.sh "$HOME/marsdog-life-system-orin"
~~~

安装脚本构建当前灵猫克隆 `HEAD` 对应的工作区，默认放在 `~/capo_scan_ws/<提交号>`。它在构建副本中启用控制器的仿真时钟和 Marsdog 转弯控制，让轨迹标记使用规划坐标系 `odom`，并发布巡游候选点。已有工作区更新后也需运行一次安装脚本，再重新启动 SCAN。构建结束会打印 ROS 环境脚本路径。

在终端 A 启动 Marsdog 家庭仿真。先按第 4.5 节建图并保存数据库，或直接使用已有的 CPU RGB-D 地图。停止 Nav2 和键盘节点后，用 SCAN 探索已观测的可通行区域。

~~~bash
cd ~/Marsdog-odom
ROS_DOMAIN_ID=74 ROS_LOCALHOST_ONLY=1 \
  bash scripts/run_marsdog_gazebo.sh --world house --scenario cmd_vel --duration 600 --viewer
~~~

在终端 B 加载 SCAN 和 RTAB-Map 定位。使用 HF-Net 地图时，按第 4.7 节同时传入数据库和模型。使用常规 CPU RGB-D 地图时，将下例的 `house_textured.db` 换成对应场景的数据库。

~~~bash
cd ~/Marsdog-odom
source /opt/ros/humble/setup.bash
SCAN_REV="$(git -C "$HOME/marsdog-life-system-orin" rev-parse HEAD)"
source "${CAPO_SCAN_WS:-$HOME/capo_scan_ws}/$SCAN_REV/install/local_setup.bash"
export ROS_DOMAIN_ID=74 ROS_LOCALHOST_ONLY=1
ros2 launch "$PWD/launch/marsdog_house_scan.launch.py" \
  database_path:="$HOME/marsdog_maps/house_textured.db" use_rviz:=true
~~~

`use_rviz:=true` 打开 SCAN 专用视图，固定坐标系为 `map`。绿色箭头显示 CAPO 位姿，浅蓝线显示 SCAN 收到的参考路径，黄到红的曲线显示优化后的局部轨迹，白色球显示规划器处理的航点，紫色小球显示最近一次选路中通过地图和方向检查的候选点。巡游按方向、距离和访问记录给候选点打分。**SCAN Collision Footprint** 同时显示前方的蓝色圆柱和后方的橙色圆柱，随机身姿态更新。红色点云显示 D435i 深度构建的占用体素，在 Displays 中还可打开膨胀体素、深度点云和局部 A* 绕障路径。

在终端 C 使用相同的 Humble 和 SCAN 环境及 ROS 域，开始 30 秒探索。`Ctrl+C` 可提前结束。客户端提交 SCAN 的空间巡游任务，转发前后速度和偏航速度到 Gazebo 的 `/cmd_vel`。结束时会撤销任务，打印 SCAN 基于 CAPO 里程计确认的停车结果。准备切回 Nav2 时，先结束客户端和终端 B 的启动组，再按第 4.5 节启动定位导航。

SCAN 直接订阅 RTAB-Map 的 `/map`。和最初的接入版本一样，额外的全局障碍膨胀为 0 m，巡游只检查路径中心线上的已知可通行格。局部深度规划使用双圆柱足迹，半径 0.23 m、偏移 0.13 m。局部障碍保留时间为 20 秒仿真时间，从最后一次深度观测开始计时。跟踪朝向偏差超过 0.80 rad（约 46°）时先转向。前视时间为 1.15 s，接续下一个巡游目标时尽量保留可行轨迹。SCAN 和 Gazebo 家庭场景共用 `config/marsdog_house_velocity.json` 中的指令限幅。

控制器从 CAPO 实测位姿瞄准轨迹前视点，随着朝向误差增大逐步降低线速度。行进方向接近原始地图的占用格时，按可用制动距离进一步收速，并保持偏航跟踪。速度计算预留 0.10 m 制动余量，覆盖栅格分辨率和收脚滑移。正常跟踪时限制线速度和角速度的变化率。直线速度上限为 0.30 m/s，角速度上限为 0.80 rad/s。

当实际位姿已越过当前前视点，控制器会在曲线前方的有限范围内寻找最近的局部位置。机器人仍贴近该段曲线时，控制器把参考进度推进到该位置，再计算前视方向。Gazebo 的转向控制用 `/SMX/Odom` 的偏航角计算航向误差，并用实测偏航角速度提前减小转向指令。参考进度到达局部轨迹末端且机器人在终点容差内时，控制器停止前进和转向。

~~~bash
cd ~/Marsdog-odom
source /opt/ros/humble/setup.bash
SCAN_REV="$(git -C "$HOME/marsdog-life-system-orin" rev-parse HEAD)"
source "${CAPO_SCAN_WS:-$HOME/capo_scan_ws}/$SCAN_REV/install/local_setup.bash"
export ROS_DOMAIN_ID=74 ROS_LOCALHOST_ONLY=1
python3 -B integration/marsdog_scan_tour.py --seconds 30
~~~

要指定一个 SCAN 目标，先结束巡游或键盘控制，再在同一环境中启动点选客户端。

~~~bash
python3 -B integration/marsdog_scan_tour.py --rviz-goal --seconds 60
~~~

在 RViz 选择 **2D Goal Pose**，点击白色空闲格并释放鼠标。客户端把点击的 `map` 坐标转换到 `odom`，通过 `/robot_scan/execute` 提交 `follow` 的固定点任务，并通过任务租约转发速度。SCAN 用 RTAB-Map 的全局栅格检查目标点，未知格、占用格和地图外的点会返回 `NO_VALID_GOAL`。沿途由 D435i 深度构建的局部障碍地图判断通行，轨迹可经过全局地图的未知区。以目标的平面位置为准，进入 0.18 m 范围后停车。完成或失败后可以继续点选另一个目标，`Ctrl+C` 可取消当前任务。需要事先搜索经过门口的全局路线时，使用 Nav2 的地图导航入口。

固定点任务下，原地转向的累计角度达到 360°，且期间的有效行进不足 0.18 m 时，SCAN 返回 `NO_PROGRESS` 并确认停稳。此时可以重新点选附近的空闲点作为途经点。

如果停在局部轨迹末端，且 3 秒内没有恢复行走，固定点任务会返回 `NO_VALID_GOAL` 并确认停稳。停稳后可直接点选下一个目标。

在 `elephant` 上重新建图并导出 0.05 m/格的栅格，在线建图和重开数据库各完成一次约 0.9 m 的 Nav2 目标，地图平面终点误差分别为 6.9 cm 和 8.3 cm。历史版本 `4e7041d` 以 0.32 m/s 和 0.55 rad/s 的指令上限进行了 80 秒巡游测试，真值累计行程 9.82 m，机身中心离墙最近约 0.43 m。按导航足迹和场景墙体估算，最小分离距离约为 0.09 m。测试前 30 仿真秒的平均行进速度约为 0.22 m/s，包含等待和转向。后段停在局部地图的未知边缘，任务结束时 SCAN 确认停稳。

历史版本 `e29244a` 使用 0.42 m 全局膨胀与带制动余量的控制器，在 27 秒巡游中累计行程 8.54 m，机身中心离墙最近约 0.49 m。

### 4.7 加载 HF-Net 家庭地图

按第 4.5 节启动 Gazebo。HF-Net CPU 前端每秒处理最多一组同步 RGB-D，发布局部特征和全局描述子。RTAB-Map 用这些特征在已有数据库中定位并发布 `map → odom`。Nav2 和 SCAN 使用该地图、CAPO 里程计和 D435i 深度避障。

在 `elephant` 上，数据库和模型已经就位。另一台机器需要复制数据库和同一份 640×480 ONNX 模型，并在 `~/capo_sim_venv` 中安装 `onnxruntime`。模型包含 256 维局部描述子和 4096 维全局描述子，来源为官方 HF-Net。模型与数据库作为部署数据保存。[HF-Net 源码和权重](https://github.com/ethz-asl/hfnet)

终端 B 启动 Nav2 定位导航。地图出现后，在 RViz 用 **2D Goal Pose** 发送已知空闲区的目标。

```bash
cd ~/Marsdog-odom
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=74 ROS_LOCALHOST_ONLY=1
HFNET_DB="$HOME/marsdog_maps/hfnet-params-20261202.xTFxXP/hfnet-cpu.db"
HFNET_MODEL="$HOME/models/marsdog-hfnet/hfnet-640x480.onnx"
ros2 launch "$PWD/launch/marsdog_house_nav.launch.py" \
  database_path:="$HFNET_DB" hfnet_model:="$HFNET_MODEL" \
  localization:=true use_nav2:=true use_rviz:=true
```

切到巡游前，结束上述导航启动组，在同一终端启动 SCAN。

```bash
SCAN_REV="$(git -C "$HOME/marsdog-life-system-orin" rev-parse HEAD)"
source "${CAPO_SCAN_WS:-$HOME/capo_scan_ws}/$SCAN_REV/install/local_setup.bash"
ros2 launch "$PWD/launch/marsdog_house_scan.launch.py" \
  database_path:="$HFNET_DB" hfnet_model:="$HFNET_MODEL" use_rviz:=true
```

这张地图在默认出生点下方有几格未知栅格。从默认出生点运行 SCAN 时，先按第 4.5 节用键盘低速前进约 0.35 m，进入 RViz 上的白色空闲区。退出键盘节点，再按第 4.6 节在终端 C 启动巡游或点选客户端。

在 `elephant` 上复测了两个入口，都取得了已存关键帧的 HF-Net 视觉匹配。Nav2 完成了 0.90 m 的目标，地图坐标下的终点误差为 7.6 cm。SCAN 从已知空闲格开始执行 20 秒巡游，真值累计行程约 4.6 m，结束后确认停稳。测试数据库在退出前后逐字节一致。

Gazebo 已离开默认出生点时，重新启动定位可能让 RTAB-Map 先以地图原点为初值。RViz 若出现错位，先结束正在运行的巡游或导航任务，用 **2D Pose Estimate** 在地图上点选机器人当前的大致位置，并拖出实际朝向。此操作通过 `/initialpose` 更新 RTAB-Map 的初值，无需重启 Gazebo。视觉匹配成功前，地图位姿使用该初值和 CAPO 里程计。

在同一 ROS 域执行 `ros2 topic echo /info --field loop_closure_id` 和 `ros2 topic echo /info --field proximity_detection_id` 可查看是否匹配到保存的关键帧。任一字段大于 0 表示该帧匹配成功。机器狗静止在没有足够共同特征的位置时，可以用键盘低速转向，让相机看到建图时观察过的墙面或家具，再确认匹配和 RViz 位姿。
