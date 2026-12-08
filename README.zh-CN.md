# isaac_ros_io

Isaac Sim 的 ROS 2 I/O 插件。负责仿真的全部 ROS 2 输入与输出：`/clock`、
`/joint_states`、`/joint_command`，以及
传感器（相机、LiDAR、IMU），以 `isaacsim.ros2.bridge` 的 OmniGraph 节点构建。
isaac repo 本身不涉及 ROS，在 play 前调用本插件。

请勿与 NVIDIA Isaac ROS（`isaac_ros_*`）混淆。

## 当前状态

尚未发布。开发镜像和冒烟测试已可使用。`seed/` 下仍是从 isaac 抽出的种子代码，
无法独立运行。目标与验证
项目见 [#3](https://github.com/ycpss91255-lab/isaac_ros_io/issues/3)；插件接口见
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

需要 GPU 的集成测试运行方法见 [doc/integration/RUNNER.md](doc/integration/RUNNER.md)（仅繁体中文）。

## 来源

从
[ycpss91255-lab/isaac @ c068e3a](https://github.com/ycpss91255-lab/isaac/tree/c068e3a)
根据 [issue #309](https://github.com/ycpss91255-lab/isaac/issues/309) 抽出。
于 [#4](https://github.com/ycpss91255-lab/isaac_ros_io/issues/4) 由 `isaac_ros2` 更名为 `isaac_ros_io`。

各文件来源对照表见 [SOURCE.md](SOURCE.md)。

## 许可证

[Apache-2.0](LICENSE)
