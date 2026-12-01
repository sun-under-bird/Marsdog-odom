# Marsdog 模型与运行资产

- `marsdog_v17/` 来自所提供的 Marsdog V1.7 实测机械模型，保留 `quadruped.urdf` 和相对路径下的全部网格。它也是 Gazebo 移植使用的机械模型。
- `marsdog_sdk/sim/` 来自 Marsdog V1.7 Roll2100 SLAM SDK v0.2.0，包含 MuJoCo 场景、策略和配置，以及 CPython 3.10 和 3.12 的原版运行器。
- `marsdog_sdk/sdk/` 包含原 SDK 的 LowState ABI、IDL、DDS 配置以及 x86_64 / aarch64 订阅库和读取工具。[LowState 接口](marsdog_sdk/LOWSTATE.md)

SDK 场景的第三方声明随原文件保留。[场景来源](marsdog_sdk/sim/scene/UPSTREAM.md) · [Menagerie 模型许可证](marsdog_sdk/sim/scene/LICENSE-Menagerie-Unitree-Go2.txt)

`turtlebot3_house/` 保存灵猫仿真使用的固定版本的房屋 SDF 和家具素材。房屋来自 ROBOTIS TurtleBot3 Simulations 的 `a35a56c` 提交，使用 Apache 2.0。[房屋模型](https://github.com/ROBOTIS-GIT/turtlebot3_simulations/tree/a35a56c8b04877dc89772b598084d8ce648a9023/turtlebot3_gazebo/models/turtlebot3_house) · [许可证](turtlebot3_house/licenses/turtlebot3-0-LICENSE)

咖啡桌（Nate Koenig）、垃圾桶（Nate Koenig）、信箱（Cole Biesemeyer、Nate Koenig）和大理石桌（Ian Chen）的网格和纹理来自 OSRF Gazebo Models 的 `8163eb4` 提交，使用 CC BY 3.0。咖啡桌网格中的纹理引用改为相对路径，运行时将 Classic 材质脚本转换为 Gazebo Fortress 可用的材质。[家具来源](https://github.com/osrf/gazebo_models/tree/8163eb4b5e7e21985c6591d1c0bfb56468c0093f) · [许可证](turtlebot3_house/licenses/gazebo_models-LICENSE)

`turtlebot3_house/textures/` 包含本项目制作的橡木地板、砖墙和壁纸纹理。家庭场景启动时，Gazebo Fortress 的 OGRE2 渲染器将它们用作墙面和地面的 PBR 底色贴图。
