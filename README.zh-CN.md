# isaac_ros_io

Isaac Sim 的 ROS 2 I/O 插件，负责仿真的所有 ROS 2 输入和输出。
它通过 `isaacsim.ros2.bridge` 的 OmniGraph 节点连接
`/clock`、`/joint_states`、`/joint_command` 和传感器 I/O（相机、激光雷达、IMU）。
isaac 宿主会在开始播放前调用此插件。

本项目与 NVIDIA Isaac ROS（`isaac_ros_*`）是两个不同的项目。

## 功能

- **Isaac Sim 原生 ROS 2 桥接。** 所有 ROS 2 话题都使用
  `isaacsim.ros2.bridge` 的 OmniGraph 节点。插件不会在 Kit 中加载
  `rclpy`，也不会实现独立的 ROS 节点。
- **额外提供 ROS 输出。** isaac 的 Python 输出 API 始终可用。
  挂载此插件后会增加 ROS 输出。计划在构建镜像时，通过在 isaac 的
  `[plugins]` 中列出此插件来选择启用 ROS 输出，仍待
  [isaac#433](https://github.com/ycpss91255-lab/isaac/issues/433) 和
  [base#2021](https://github.com/ycpss91255-lab/base/issues/2021) 完成。
  运行时开关 `ISAAC_OUTPUT_MODE` 已在 [isaac#597](https://github.com/ycpss91255-lab/isaac/issues/597) 中移除。
- **ROS 由插件负责。** isaac 本身不包含 ROS 代码或配置。
  ROS 话题、QoS、DDS 配置文件和 ROS 环境配置均由本仓库管理。
  集成接口仅包括 `ISAAC_IO_PLUGIN`（`attach(stage, robot_prim, config)`）
  和 `plugin.toml`。Fast DDS 配置文件位于 `config/`（见
  [Fast DDS 配置文件](#fast-dds-配置文件)）。
  `plugin.toml` 尚无 `[env]` 表（见
  [isaac#433](https://github.com/ycpss91255-lab/isaac/issues/433) 和
  [isaac#671](https://github.com/ycpss91255-lab/isaac/issues/671)）。

## 关节命令

`/joint_command` 使用 Isaac Sim 内置的
`ROS2SubscribeJointState` → `IsaacArticulationController` 连接。
命令原样传递，插件不会筛选、限幅或转换命令。
如果没有非被动关节，OmniGraph 就不会创建命令订阅节点和关节组控制器节点。

对于以下情况，插件只在挂载时记录警告。
当前使用的物理引擎仅在挂载时检测一次。

- 如果场景的 `metersPerUnit` 与 1 不相等（按数值是否接近判断），
  且 articulation 包含移动关节，`IsaacArticulationController` 似乎会以场景单位
  应用移动关节的位置和速度目标值。`/joint_states` 以 SI 单位发布。
- 如果当前使用 Newton，且关节在 USD 中显式设置了有限且非负的
  `physxJoint:maxJointVelocity`，Newton 似乎未应用该上限。
  PhysX 会应用。
- 被动关节没有 `DriveAPI`，因此不会响应 `/joint_command`。

驱动程序只能发送与各关节 USD 驱动模式相符的字段
（`position`、`velocity` 或 `effort`），并须跳过被动关节。
如果场景不以米为单位，驱动程序必须以场景单位发送移动关节的位置和速度目标值。
如果场景不采用 SI 单位，驱动程序必须以场景的力和扭矩单位发送 `effort`。

## 已知的上游问题

1. `IsaacArticulationController` 以场景单位应用移动关节的位置和速度指令，
   但文档标明的单位分别是 m 和 m/s。
   当 `metersPerUnit = 0.01` 时，0.5 m/s 的指令会以 0.005 m/s 应用，
   0.3 m 的指令则会以 0.003 m 应用。PhysX 和 Newton 都会出现这种情况。
   NVIDIA 确认文档与代码对移动关节单位的定义不一致，并表示会修正。
   请使用以米为单位的场景（`metersPerUnit = 1`）。
   （[#54](https://github.com/ycpss91255-lab/isaac_physics_test/issues/54)、
   [IsaacSim#977](https://github.com/isaac-sim/IsaacSim/issues/977)）
2. Newton 不会应用已设置的 `maxJointVelocity`。Newton 会从 USD 读取
   12.56 rad/s 的上限，但下达 20 rad/s 的指令后，速度在 Newton 上稳定在
   20.00 rad/s，在 PhysX 上则稳定在 12.56 rad/s。
   NVIDIA 已复现此问题，并确认 Newton 的 MuJoCo 求解器不支持
   `joint_velocity_limit`。NVIDIA 会在文档中说明此限制并添加警告。
   是否强制执行此上限仍未决定。PhysX 会限速且不发出提示。
   使用 Newton 时，临时解决办法是在自己的控制器或驱动程序中限制速度指令，
   或使用驱动器的出力上限或阻尼。请勿依赖 Newton 的 `maxJointVelocity`。
   （[#55](https://github.com/ycpss91255-lab/isaac_physics_test/issues/55)、
   [IsaacSim#978](https://github.com/isaac-sim/IsaacSim/issues/978)）
3. OmniGraph 扩展必须在 Kit 启动时启用。如果到运行时才启用，
   OmniGraph USD 模式就不会出现在 USD 模式注册表中，导致图无法创建。
   NVIDIA 已关闭上游议题，且不会修复。Isaac Lab 在 3.1 版弃用 Kit 启动方式，并在 3.2 版将其移除。
   `plugin.toml` 已配置为在启动时启用这些扩展。如果缺少该模式，`attach` 会在设置图之前停止，并在错误消息中说明修复方法。
   （[IsaacLab#9133](https://github.com/isaac-sim/IsaacLab/issues/9133)、
   [#43](https://github.com/ycpss91255-lab/isaac_ros_io/issues/43)）

第 1、2 项均已通过最小示例复现并报告给上游，NVIDIA 已确认这两个问题。
验证结果记录在上述 isaac_physics_test 议题中。
对于第 1、2 项，插件保留内置连接，只会发出警告。
这一决定记录在 [#31](https://github.com/ycpss91255-lab/isaac_ros_io/issues/31) 中。

## 与 isaac 集成

下图展示了包含此插件的镜像计划采用的集成流程。

```mermaid
flowchart TD
    A["Install the plugin by tag at image build time (pending: isaac#433, base#2021)"]
    A --> B["Set env before Kit boots (pending: isaac#671)"]
    B --> C["Launch Kit with kit_args from plugin.toml and resolve the entry point from plugin.toml (pending: isaac#670)"]
    C --> D["Make the plugin importable (import path) (pending: isaac#670 discussion)"]
    D --> E["Load the stage"]
    E --> F["Host calls attach(stage, robot_prim, config) before play"]
    F --> G["Build the core I/O graph"]
    G --> H["Set up sensor publishers when enabled and sensors are found"]
```

isaac 和 base 端还有以下待办事项。

- 在 isaac 端构建镜像时，按标签安装插件。
  [isaac#433](https://github.com/ycpss91255-lab/isaac/issues/433)
- 在 base 模板端构建镜像时，按标签安装插件。
  [base#2021](https://github.com/ycpss91255-lab/base/issues/2021)
- 从 `plugin.toml` 读取 `kit_args` 和入口点。导入路径也在同一议题中讨论。
  [isaac#670](https://github.com/ycpss91255-lab/isaac/issues/670)
- 在 Kit 启动前应用插件的环境变量。
  [isaac#671](https://github.com/ycpss91255-lab/isaac/issues/671)

## 当前状态

尚未正式发布。插件包位于 `src/isaac_ros_io/`，
提取出的种子代码位于 `seed/`。开发镜像和冒烟测试均已可用。
目标和验证项见 [#3](https://github.com/ycpss91255-lab/isaac_ros_io/issues/3)，
插件接口见 [#6](https://github.com/ycpss91255-lab/isaac_ros_io/issues/6)。

## 依赖项

- Isaac Sim 6.x
- ROS 2 Humble
- `isaacsim.ros2.bridge` 扩展

## 开发

开发镜像通过 `ycpss91255-lab/base` 模板使用 NVIDIA 官方的
`nvcr.io/nvidia/isaac-sim:6.2.0.1` 镜像。运行 `just docker build`
可构建镜像，运行 `just docker build test` 则会构建镜像并运行冒烟测试。

需要 GPU 的集成测试运行方法见 [doc/integration/RUNNER.md](doc/integration/RUNNER.md)（仅繁体中文）。

## Fast DDS 配置文件

- `config/fastdds.xml` — 同一主机（含跨容器）。仅使用 UDPv4，
  并禁用内置传输（含 SHM）。
- `config/fastdds_tcp_server.xml` — 跨网络的 Isaac 发布端，监听 TCP 端口 42100。
- `config/fastdds_tcp_client.xml` — 远程订阅端，连接到服务器。
  请根据实际网络修改特定环境的地址 `10.2.23.83:42100`。

在同一台主机上，如果 Isaac Sim 和 ROS 2 容器都使用主机网络和 Fast DDS
默认配置，两个方向都收不到数据。Fast DDS 会选择共享内存（SHM）传输，
但容器之间没有共享 `/dev/shm`。`ros2 topic list` 仍会列出话题，
两端也都不会记录错误。见 [#45](https://github.com/ycpss91255-lab/isaac_ros_io/issues/45)。

在 Kit 启动前，在 Isaac Sim 进程的环境中将 `FASTRTPS_DEFAULT_PROFILES_FILE`
设为 `config/fastdds.xml` 的绝对路径。ROS 2 端保持原有配置即可通过 UDP
双向通信。如果无法修改 Isaac Sim 的启动方式，请改在 ROS 2 端启动节点前设置此变量。

请避免使用 `--ipc=host`。主机的 `/dev/shm` 中残留的
`carb-RStringInternals-*` 段可能导致 Kit 启动失败。即使共享
`/dev/shm`，段权限也可能使 Isaac Sim 无法读取由其他 UID 拥有的 SHM 段。

使用 TCP 时，请在启动 Isaac Sim 和 ROS 2 节点前，在各进程的环境中将
`FASTRTPS_DEFAULT_PROFILES_FILE` 设为对应的服务器或客户端配置文件的绝对路径。

待支持在 Kit 启动前设置环境变量后，插件将通过 `plugin.toml` 的
`[env]` 表指定 UDP 配置文件。见 [isaac#671](https://github.com/ycpss91255-lab/isaac/issues/671)。

## 来源

根据 [issue #309](https://github.com/ycpss91255-lab/isaac/issues/309)，从
[ycpss91255-lab/isaac @ c068e3a](https://github.com/ycpss91255-lab/isaac/tree/c068e3a)
提取，并在 [#4](https://github.com/ycpss91255-lab/isaac_ros_io/issues/4) 中从
`isaac_ros2` 更名为 `isaac_ros_io`。

各文件的来源见 [SOURCE.md](SOURCE.md)。

## 许可证

[Apache-2.0](LICENSE)
