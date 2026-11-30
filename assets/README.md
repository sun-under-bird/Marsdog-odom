# Marsdog 模型与运行资产

- `marsdog_v17/` 来自所提供的 Marsdog V1.7 实测机械模型，保留 `quadruped.urdf` 和相对路径下的全部网格。它也是 Gazebo 移植使用的机械模型。
- `marsdog_sdk/sim/` 来自 Marsdog V1.7 Roll2100 SLAM SDK v0.2.0，包含 MuJoCo 场景、策略和配置，以及 CPython 3.10 和 3.12 的原版运行器。
- `marsdog_sdk/sdk/` 包含原 SDK 的 LowState ABI、IDL、DDS 配置以及 x86_64 / aarch64 订阅库和读取工具。[LowState 接口](marsdog_sdk/LOWSTATE.md)

SDK 场景的第三方声明随原文件保留。[场景来源](marsdog_sdk/sim/scene/UPSTREAM.md) · [Menagerie 模型许可证](marsdog_sdk/sim/scene/LICENSE-Menagerie-Unitree-Go2.txt)
