# Marsdog 真机里程计接入

当前已实现 **LowState V1 原生 DDS → ROS 2 IMU/JointState → CAPO → 里程计与 TF**。
2026-11-11 在本机 Ubuntu 22.04 / x86_64 / ROS 2 Humble 上，用交付 SDK 的原生 DDS
仿真发布端验证通过。尚未连接目标算力板或完成真机标定，本文的默认模型参数是接入起点。

用户已确认目标板是 **RK3588，已安装 ROS 2 Humble**。部署使用 SDK 的 `sdk/aarch64/`
库，在板端从源码编译 CAPO。SDK 的 ARM64 库和读取工具已做 ELF 静态检查，尚未在板端运行。
Humble 已安装不等于已确认底层系统版本；以下 apt 命令以 Ubuntu 22.04 为基准。

## 输出接口

| 输出 | 类型 | 坐标系 / 用途 |
|---|---|---|
| `/SMX/Odom` | `nav_msgs/msg/Odometry` | `odom` 中的三维位姿，`child_frame_id=base_link`，速度在机身系 |
| `/SMX/Odom_2D` | `nav_msgs/msg/Odometry` | 平面位姿，`child_frame_id=base_footprint`，速度在该子坐标系 |
| `/tf` | `tf2_msgs/msg/TFMessage` | `odom → base_footprint` |
| `/SMX/ContactEstimate` | `std_msgs/msg/Float64MultiArray` | 接触估计诊断 |
| `/marsdog/lowstate_status` | `std_msgs/msg/String` | JSON：收包、发布、拒绝计数、会话及最近错误，1 Hz |
| `/marsdog/lowstate_raw` | `std_msgs/msg/String` | 可选原始 LowState JSON，保留各轴时间和有效位；无效数值为 null |

**发布频率取决于有效、已对齐的输入。** 本次 SDK 原生 DDS 为 50 Hz，最终 10 秒测试各收到 499 条
2D/3D 里程计、499 条 TF 和 499 条原始数据；这与之前直接仿真桥的 500 Hz 不同。真机频率需要实测。

默认不发布名为 `/odom` 的话题。需要该名称时，在配置中把 `pub_odom2d_topic` 改成 `/odom`，
或者让下游节点直接订阅 `/SMX/Odom_2D`。

## 1. 准备算力板和板端数据

- 基准环境：Ubuntu 22.04 + ROS 2 Humble；SDK 提供 x86_64 和 aarch64 的库。
  本次只实际验证了 x86_64；ARM64 必须在目标板原生编译并验证 SDK 动态库。
- 在算力板克隆仓库，从仓库根目录执行后续命令。订阅所需 SDK 随仓库的 `assets/` 提供。
- 板端运行方先启动真实 LowState 发布程序。交付资料给出了协议及订阅库，但没有可由本仓库
  启动的实机发布命令。需要确认其持续发布 `rt/marsdog/lowstate_v1`、类型 `marsdog::LowStateV1`，
  原生 DDS domain 默认为 **42**。
- CAPO 订阅状态计算里程计；机器人现有运动控制程序负责站立、步态和速度指令。

在已经装好 ROS 2 Humble 的算力板安装构建和运行依赖：

```bash
sudo apt update
sudo apt install build-essential cmake python3-colcon-common-extensions \
  python3-rosdep libddsc0
source /opt/ros/humble/setup.bash
rosdep install --from-paths . --ignore-src -r -y --rosdistro humble
bash scripts/setup_marsdog_hardware.sh
```

若尚未初始化 rosdep，先执行一次 `sudo rosdep init`，再执行 `rosdep update`。
构建默认安装到 `~/capo_marsdog_ws/install`，可用 `CAPO_MARSDOG_WS` 修改。
真机构建脚本默认使用 2 个编译任务；内存较小时用 `CAPO_BUILD_JOBS=1 bash scripts/setup_marsdog_hardware.sh`。
真机运行只需 ROS 2 和 SDK 的原生 DDS 订阅库，仿真依赖可省略。

在 RK3588 上先用 `uname -m` 确认系统报告 `aarch64`，用 `cat /etc/os-release` 确认系统版本。
`ldd --version` 可查看 glibc 版本：随包的 ARM64 `lowstate-read` 工具需要 glibc ≥ 2.34，
Ubuntu 22.04 的 glibc 2.35 满足；SDK 共享库自身的 glibc 符号要求为 2.17。
两者均需要 `libddsc.so.0`。不能把这台 x86_64 开发机的构建产物直接复制到 ARM64 板端使用。

## 2. 先确认收到真机状态

```bash
export MARSDOG_SDK="$PWD/assets/marsdog_sdk"
"$MARSDOG_SDK/sdk/$(uname -m)/bin/lowstate-read" --domain 42 --count 5
```

如果缺 `libddsc.so.0`，确认安装了 `libddsc0`。如果没有数据，先核对发布端、域和网卡。
SDK 的 `sdk/loopback.xml` 只适用于同机通信；跨机器连接时不能继续指向它。可让 Cyclone DDS
自动选择网卡，或使用板端确认的网卡/对端配置。首次建议将桥接节点和真机状态发布端放在同一算力板。

注意两种域各自独立：

- `dds_domain:=42`：Marsdog 原生状态接口的域。
- `ROS_DOMAIN_ID`：桥接后的 ROS 2 网络域，需与可视化、SLAM、导航节点一致；不要求也设成 42。

跨主机使用 ROS 2 时在两端设置相同的 `ROS_DOMAIN_ID`，并设 `ROS_LOCALHOST_ONLY=0`。
原生 DDS 的 QoS 是 Best Effort / Volatile / Keep Last 1，SDK 读取器已负责该配置。
桥接后的 IMU、JointState 用 Reliable，与当前 CAPO 订阅配置匹配。

## 3. 配置与启动

仓库提供完整的 `config/marsdog_hardware.yaml`，已包含新 URDF 的四条运动链、两腰关节、
14 轴映射、质量、足半径和 IMU 外参，`use_sim_time=false`。
不要直接使用不含完整几何参数的 `config/marsdog_sim.yaml` 模板启动真机。

先复制一份配置，校准结果保存在自己的文件中：

```bash
cp -n config/marsdog_hardware.yaml "$HOME/marsdog_hardware.yaml"
export MARSDOG_SDK="$PWD/assets/marsdog_sdk"
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
bash scripts/run_marsdog_hardware.sh config:="$HOME/marsdog_hardware.yaml"
```

等效的 ROS 启动命令：

```bash
source /opt/ros/humble/setup.bash
source ~/capo_marsdog_ws/install/setup.bash
ros2 launch fusion_estimator marsdog_capo_hardware.launch.py \
  sdk_path:="$MARSDOG_SDK" dds_domain:=42 config:="$HOME/marsdog_hardware.yaml"
```

两路输入是 `/marsdog/imu` (`sensor_msgs/Imu`) 和 `/marsdog/joint_states`
(`sensor_msgs/JointState`)。JointState 必须包含 14 轴的位置、速度和力矩，
第 13、14 轴分别为腰 yaw、腰 pitch。SDK 已采用 URDF 方向和前/左/上机身轴，
不能再套一次接线极性或 `diag(-1,-1,1)`。加速度保留静态重力相关响应。

### 时间、异常和重启

桥接节点缓存每个电机及三类 IMU 的独立样本，在各通道都有历史覆盖的共同时间插值：
关节、加速度、角速度线性插值，姿态 SLERP。无历史覆盖时等待，不外推。
对齐后 IMU 和 JointState 使用相同 ROS 时间戳，满足 CAPO 的同步输入要求。

SDK 的时间是发布主机的**收包/解析时间**，不是全部传感器统一的硬件采样时间。
桥接将首个可用帧的源单调时间锚定到接收端 ROS 时间，再保留源时间间隔；
这避免直接相减两台主机的单调时钟，但不能消除初始网络延迟、传感器内部延迟或长期时钟漂移。
与独立相机/雷达融合前还需测量对时；ROS 时间跳变或明显延迟会停止本次运行。

默认最大源数据年龄 50 ms、最新样本跨度 30 ms、可连续积分的间隔小于 100 ms。
无效位、NaN、过期数据、已有效上报的电机故障会拒绝该帧。
启动 20 秒没有有效输入、运行中 1 秒无有效输入、来源重启或时间回退时，整个 launch 退出。
修复来源后重新启动，里程计原点重新建立；不会自动跨断流继续积分或保持发布旧位姿。
这些门限是初值，先检查状态日志和实测收包率，再依据真实数据调整。

## 4. 检查话题并录制

第二个终端使用相同 ROS 环境和 ROS_DOMAIN_ID：

```bash
source /opt/ros/humble/setup.bash
source ~/capo_marsdog_ws/install/setup.bash
ros2 topic hz /marsdog/imu
ros2 topic hz /marsdog/joint_states
ros2 topic hz /SMX/Odom_2D
ros2 topic echo /SMX/Odom --once
ros2 topic echo /marsdog/lowstate_status --once
ros2 run tf2_ros tf2_echo odom base_footprint
```

每个 `topic hz` 会持续运行，用 Ctrl+C 结束后再执行下一条。
首次采集建议在配置的 `marsdog_lowstate_bridge.ros__parameters` 下设 `publish_raw: true`，
然后录制完整输入和输出，以便复核异步对齐、有效位和力矩：

```bash
ros2 bag record -o marsdog_first_hardware \
  /marsdog/lowstate_raw /marsdog/lowstate_status \
  /marsdog/imu /marsdog/joint_states \
  /SMX/Odom /SMX/Odom_2D /SMX/ContactEstimate /tf /tf_static
```

先录静止 60–120 秒、站立、各关节及腰部缓慢运动，再记录已知距离的低速直行、转弯和停步。
用实际距离/角度或外部轨迹评估；仿真的 15.03 cm 方形 RMSE 不能当作真机精度。

## 5. 接到现有 SLAM / 导航

平面里程计输入选 `/SMX/Odom_2D`。当前 CAPO 只发布 `odom → base_footprint`；
机器人驱动或姿态转换节点还需要提供与该平面底座一致的 `base_footprint → base_link`
动态高度/倾斜变换。`robot_state_publisher` 可以用 URDF 和关节状态发布机身到各连杆的变换，
但不会自动生成 URDF 根节点上方的 `base_footprint → base_link`。
传感器安装变换也需要接在同一棵 TF 树中。

若现有驱动或融合节点已发布 odom 相关 TF，先指定唯一发布方；可将 CAPO 配置的
`pub_odom2d_tf_enable` 设为 false，只使用里程计消息。SLAM 的 `map → odom` 仍由定位节点负责。
当前里程计协方差采用固定初值，接入融合器前应按实测误差设置下游噪声模型。

## 6. 尚需实机标定

| 配置/信号 | 当前起点 | 实机需确认 |
|---|---|---|
| `robot_mass_kg` | 新 URDF 总质量约 8.302672 kg | 含电池、线束和载荷的工作重量 |
| `imu_position_body` | URDF 名义外参 | 实际安装位置、零偏、噪声、姿态参考和延迟 |
| `foot_radii` | 球形脚半径 0.022 m | 受载接触点、脚垫形变，确认滚动补偿是否适用 |
| `torque_scale` / `torque_offset_nm` | 各轴 1 / 0 | 输出轴力矩 = scale × 驱动反馈 + offset；确认传动侧、符号和标定 |
| 关节/腰部 | SDK 的 URDF 方向和零位 | 实际站姿、腰 pitch 零位/限位；历史样例有负角度与模型限位不一致 |
| `foot_force_threshold` | 仿真初值 −8 N | 按真实载荷、力矩反馈和触地数据调整 |

当前原生 V1 不含电流 Iq；不能直接从此接口实时走 Iq 换算路径。
噪声条件下，角速度差分补偿也需要评估滤波和延迟。先做里程计观测与记录，再评价能否满足导航要求。

## 开发机重新导出几何 / 验证

已有完整配置可直接部署，算力板无需运行导出工具。机械模型更新后，在具备仿真依赖的开发机运行：

```bash
~/capo_sim_venv/bin/python -B integration/export_marsdog_hardware_config.py \
  --sdk "$MARSDOG_SDK" --urdf /path/to/quadruped.urdf --output /tmp/marsdog_new.yaml
```

输出文件必须不存在，避免覆盖人工标定文件；将新几何与自己的标定配置比对合并。
导出头部记录了 URDF SHA256。

接口单元测试：

```bash
MARSDOG_SDK="$MARSDOG_SDK" python3 -B -m unittest discover -s tests -p test_marsdog_lowstate.py -v
```

本机 SDK 原生 DDS 集成检查（只使用 loopback，DDS 143、ROS 173；输出目录须不存在）：

```bash
python3 -B tests/check_marsdog_dds_pipeline.py --sdk "$MARSDOG_SDK" \
  --sim-python "$HOME/capo_sim_venv/bin/python" --output /tmp/marsdog_dds_check
```

12 项接口测试通过，原生 DDS 集成检查验证了两路里程计、TF、坐标系、单调时间戳、有限数值及断流退出。
SDK 自带发布器使用旧 2100 仿真模型，因此这项测试用于验证传输和运行接口，不用来评判新模型精度。
结果见 `reports/marsdog_hardware/validation.json`。
