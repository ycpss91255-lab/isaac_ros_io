# isaac_ros_io

Isaac Sim 的 ROS 2 I/O 插件。负责仿真的全部 ROS 2 输入与输出：`/clock`、
`/joint_states`、`/joint_command`，以及
传感器（相机、LiDAR、IMU），以 `isaacsim.ros2.bridge` 的 OmniGraph 节点构建。
isaac repo 本身不涉及 ROS，在 play 前调用本插件。

请勿与 NVIDIA Isaac ROS（`isaac_ros_*`）混淆。

## 特性

- **使用 Isaac Sim 原生 ROS 2 bridge。** 所有 ROS 2 话题均使用
  `isaacsim.ros2.bridge` 的 OmniGraph 节点。插件不会在 Kit 内加载
  `rclpy`，也不另行实现 ROS 节点。
- **叠加式输出。** isaac 的 Python 输出 API 始终可用。挂载插件后会增加 ROS
  输出。构建镜像时，在 isaac 的 `[plugins]` 中列出本插件即可选用 ROS 输出。
  运行时开关 `ISAAC_OUTPUT_MODE` 已在
  [isaac#597](https://github.com/ycpss91255-lab/isaac/issues/597) 中移除。
- **ROS 由插件负责。** isaac 本身不含 ROS 代码或配置。话题与 QoS 配置都在
  本仓库，DDS profile 和 ROS 环境配置也由本仓库负责。集成接口仅包括
  `ISAAC_IO_PLUGIN`（`attach(stage, robot_prim, config)`）和 `plugin.toml`。
  目前唯一的 Fast DDS profile 是 `seed/config/fastdds.xml` 中的种子版本。
  DDS profile 的工作由
  [#27](https://github.com/ycpss91255-lab/isaac_ros_io/issues/27) 跟踪。
  `plugin.toml` 目前还没有 `[env]` 表，见
  [isaac#433](https://github.com/ycpss91255-lab/isaac/issues/433) 和
  [isaac#671](https://github.com/ycpss91255-lab/isaac/issues/671)。

## 为什么由本插件处理 `/joint_command`

将 `ROS2SubscribeJointState` 直接连到 `IsaacArticulationController` 时，
速度限制由物理后端处理。PhysX 会截断速度但不发出警告，Newton 则不限制速度。
本插件在两个节点之间加入转发层，让两种后端以相同的方式处理命令。

- **字段选择。** 转发层按各关节的 USD DriveAPI 模式，仅应用对应字段
  （`position`、`velocity` 或 `effort`）。收到被动关节的命令时会忽略并发出警告。
  如果没有受驱动的关节，图中就不会创建命令订阅节点。
- **速度限制。** 对于采用速度控制且在 USD 中设有有限、非负的
  `physxJoint:maxJointVelocity` 的关节，正反两个方向的命令速度超出上限时，
  转发层都会截到上限并记录警告。PhysX 和 Newton 使用相同的限速逻辑。
- **单位。** ROS 关节命令采用 SI 单位。以 SI 单位完成限速后，转发层会按
  `metersPerUnit` 将移动关节的位置和速度目标换算为 stage 单位，再写入控制器。
  `effort` 原值直接传入，
  不做换算，因此只有在米、千克单位的 stage 上才是 SI。

## 与 isaac 集成

包含本插件的镜像计划采用以下集成流程：

```mermaid
flowchart TD
    A["Install the plugin by tag at image build time"] --> B["Set env before Kit boots (pending)"]
    B --> C["Launch Kit with kit_args from plugin.toml"]
    C --> D["Load the stage"]
    D --> E["Host calls attach(stage, robot_prim, config) before play"]
    E --> F["Build the core I/O graph"]
    F --> G["Set up sensor publishers when enabled and sensors are found"]
```

isaac 和 base 端尚待完成的事项：

- [ycpss91255-lab/isaac#670](https://github.com/ycpss91255-lab/isaac/issues/670)
- [ycpss91255-lab/isaac#671](https://github.com/ycpss91255-lab/isaac/issues/671)
- [ycpss91255-lab/base#2021](https://github.com/ycpss91255-lab/base/issues/2021)

## 当前状态

尚未发布。插件包位于 `src/isaac_ros_io/`，抽出的种子代码保留在
`seed/`。开发镜像和冒烟测试已可使用。目标与验证项目见
[#3](https://github.com/ycpss91255-lab/isaac_ros_io/issues/3)，插件接口见
[#6](https://github.com/ycpss91255-lab/isaac_ros_io/issues/6)。

## 依赖

- Isaac Sim 6.x
- ROS 2 Humble
- `isaacsim.ros2.bridge` extension

## 关节指令

`/joint_command` 使用 Isaac Sim 内置的 `ROS2SubscribeJointState` → `IsaacArticulationController` 连线，原样传递指令。

- 驱动程序只能发送与各关节 USD DriveAPI 模式匹配的字段，并跳过被动关节。
- 场景采用米以外的单位时，直线关节的位置和速度指令须使用场景单位。控制器文档标为米和米每秒，实际采用场景单位。`/joint_states` 以 SI 单位发布。
- 使用 Newton 时，驱动程序须自行遵守 USD 设置的 `maxJointVelocity`。场景采用非 SI 单位时，力和扭矩指令须使用场景单位。

挂载时会针对非米制场景中的直线关节、Newton 忽略的速度上限，以及没有 DriveAPI 的被动关节发出警告。物理引擎仅在挂载时检测。

## 开发

开发镜像通过 `ycpss91255-lab/base` 模板，以 NVIDIA 官方镜像
`nvcr.io/nvidia/isaac-sim:6.2.0.1` 为基础。运行 `just docker build` 构建镜像，
或运行 `just docker build test` 构建并运行冒烟测试。

## 来源

从
[ycpss91255-lab/isaac @ c068e3a](https://github.com/ycpss91255-lab/isaac/tree/c068e3a)
根据 [issue #309](https://github.com/ycpss91255-lab/isaac/issues/309) 抽出。
于 [#4](https://github.com/ycpss91255-lab/isaac_ros_io/issues/4) 由 `isaac_ros2` 更名为 `isaac_ros_io`。

各文件来源对照表见 [SOURCE.md](SOURCE.md)。

## 许可证

[Apache-2.0](LICENSE)
