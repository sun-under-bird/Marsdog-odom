# LowState V1 接口

主题为 `rt/marsdog/lowstate_v1`，类型为 `marsdog::LowStateV1`，使用 Cyclone DDS。QoS 为 Best Effort、Volatile、Keep Last 1。该主题为 Marsdog 自有的 14 轴协议。不同平台可用随包 IDL 生成本地绑定。

## C SDK

- `marsdog_lowstate_open(domain, &reader)` 创建订阅器，返回 0 或负错误码。
- `marsdog_lowstate_take(reader, &state, sizeof state)` 读取最新可用帧。返回 1 表示新帧，0 表示暂时无数据，负值表示错误。
- `marsdog_lowstate_close(reader)` 关闭订阅器。同一个句柄由一个消费线程使用。
- 编译自己的程序时包含 `marsdog_lowstate.h`，链接 `libmarsdog_lowstate.so`。以解压目录为当前目录，可向编译器传入 `-Isdk/include -Lsdk/$(uname -m)/lib -lmarsdog_lowstate`。运行时把同一 `lib/` 目录加入库搜索路径。

## 关节、IMU 与时间

- 关节数组按电机 ID 1 至 14。按映射文件解析关节名，ID 13 为腰 yaw，ID 14 为腰 pitch。角度 `q_rad`、角速度 `dq_rad_s` 和力矩 `tau_driver_nm` 采用 URDF 方向。实机力矩为驱动反馈，仿真力矩为 MuJoCo 执行器力矩。历史 CSV 中另有 `Iq`，V1 实时消息不发布电流。
- `joint_flags` 的 bit 0 表示运动反馈有效，bit 1 表示状态有效。仅在状态有效时解释 `fault_code`。仿真未生成电机硬件状态，状态有效位置 0。
- IMU 加速度单位 m/s²，包含加速度计静态重力相关响应。角速度为 rad/s。姿态四元数顺序 w、x、y、z，将机身向量旋转到姿态世界系。机身轴向前、左、上。IMU 数组时间戳与序号固定按加速度、角速度、姿态排列，`imu_flags` 的 bit 0、1、2 对应三类数据。
- 实机 `snapshot_mono_s` 是主机单调时钟的观测时间。逐轴 `feedback_mono_s` 和 `imu_mono_s` 是同一主机时钟的各自收包或解析时间，用于判断年龄和异步对齐。仿真用 MuJoCo 仿真时间，消息名称保持一致。两台主机的时钟不能直接相减。
- `session_id` 每次发布进程启动生成。用 `sample_sequence` 检查帧间跳号，收到新会话时重建时间基准。无效数值使用 NaN。有效位描述源数据是否可用，新鲜度需要由消费方结合时间戳判断。
