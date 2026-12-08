# isaac_ros_io

ROS 2 I/O plugin for Isaac Sim. It owns all ROS 2 input and output of the
simulation: `/clock`, `/joint_states`, `/joint_command`, and sensors (camera, LiDAR, IMU), built from
OmniGraph nodes of `isaacsim.ros2.bridge`. The isaac repo itself does not
touch ROS; it calls this plugin before play.

Not to be confused with NVIDIA Isaac ROS (`isaac_ros_*`).

## Features

- **Native Isaac Sim ROS 2 bridge.** All ROS 2 topics use OmniGraph nodes
  from `isaacsim.ros2.bridge`. The plugin neither loads `rclpy` inside Kit
  nor implements a separate ROS node.
- **Additive output.** isaac's Python output API is always available.
  Attaching this plugin adds ROS output. Listing the plugin in isaac's
  `[plugins]` selects ROS output at image build time. The runtime switch
  `ISAAC_OUTPUT_MODE` was removed in
  [isaac#597](https://github.com/ycpss91255-lab/isaac/issues/597).
- **ROS stays on the plugin side.** isaac itself carries no ROS code or
  configuration. Topics and QoS live in this repository, which also owns the
  DDS profile and ROS environment configuration. The integration contract is
  limited to `ISAAC_IO_PLUGIN` (`attach(stage, robot_prim, config)`) and
  `plugin.toml`. The only Fast DDS profile here is the seed copy at
  `seed/config/fastdds.xml`. DDS profile work is tracked in
  [#27](https://github.com/ycpss91255-lab/isaac_ros_io/issues/27).
  `plugin.toml` does not yet have an `[env]` table (see
  [isaac#433](https://github.com/ycpss91255-lab/isaac/issues/433) and
  [isaac#671](https://github.com/ycpss91255-lab/isaac/issues/671)).

## Why `/joint_command` is handled by this plugin

Wiring `ROS2SubscribeJointState` directly to `IsaacArticulationController`
leaves velocity limiting to the physics backend. PhysX clamps silently,
and Newton does not limit velocity. The plugin inserts a relay between
those nodes to handle commands consistently on both backends.

- **Field selection.** The relay uses each joint's USD DriveAPI mode to
  apply only the matching field (`position`, `velocity`, or `effort`).
  It ignores commands for passive joints and warns when it receives them.
  If there are no driven joints, the graph omits the command subscriber.
- **Velocity limits.** For velocity-controlled joints with a finite,
  nonnegative `physxJoint:maxJointVelocity` authored in USD, the relay
  clamps commands that exceed the limit in either direction and logs a
  warning. The same clamp runs on PhysX and Newton.
- **Units.** ROS joint commands use SI units. After clamping in SI, the relay
  converts prismatic position and velocity targets to stage units using
  `metersPerUnit` before writing them to the controller. Effort passes
  through unconverted, so it is SI only on meter-kilogram stages.

## Integration with isaac

The intended integration flow for an image that includes the plugin:

```mermaid
flowchart TD
    A["Install the plugin by tag at image build time"] --> B["Set env before Kit boots (pending)"]
    B --> C["Launch Kit with kit_args from plugin.toml"]
    C --> D["Load the stage"]
    D --> E["Host calls attach(stage, robot_prim, config) before play"]
    E --> F["Build the core I/O graph"]
    F --> G["Set up sensor publishers when enabled and sensors are found"]
```

Pending on the isaac and base sides:

- [ycpss91255-lab/isaac#670](https://github.com/ycpss91255-lab/isaac/issues/670)
- [ycpss91255-lab/isaac#671](https://github.com/ycpss91255-lab/isaac/issues/671)
- [ycpss91255-lab/base#2021](https://github.com/ycpss91255-lab/base/issues/2021)

## Current Status

Pre-release. The plugin package is in `src/isaac_ros_io/` alongside the
extracted seed code in `seed/`. The development image and smoke tests are
available. See [#3](https://github.com/ycpss91255-lab/isaac_ros_io/issues/3)
for targets and verification items and
[#6](https://github.com/ycpss91255-lab/isaac_ros_io/issues/6) for the plugin interface.

## Dependencies

- Isaac Sim 6.x
- ROS 2 Humble
- `isaacsim.ros2.bridge` extension

## Joint commands

`/joint_command` uses Isaac Sim's built-in `ROS2SubscribeJointState` → `IsaacArticulationController` wiring. Commands pass through unchanged.

- Send only the field that matches each joint's USD DriveAPI mode. Skip passive joints.
- On non-metre stages, send prismatic position and velocity in stage units. The controller applies stage units despite documenting metres and metres per second. `/joint_states` publishes in SI.
- On Newton, enforce authored `maxJointVelocity` limits in the driver. On non-SI stages, send effort in stage force or torque units.

At attach, the plugin warns about prismatic joints on non-metre stages, authored velocity limits ignored by Newton, and passive joints without DriveAPI. Engine detection runs once at attach.

## Development

The development image uses NVIDIA's official `nvcr.io/nvidia/isaac-sim:6.2.0.1`
image through the `ycpss91255-lab/base` template. Run `just docker build` to
build the image, or `just docker build test` to build and run the smoke tests.

## Origin

Extracted from
[ycpss91255-lab/isaac @ c068e3a](https://github.com/ycpss91255-lab/isaac/tree/c068e3a)
per [issue #309](https://github.com/ycpss91255-lab/isaac/issues/309).
Renamed from `isaac_ros2` to `isaac_ros_io` in
[#4](https://github.com/ycpss91255-lab/isaac_ros_io/issues/4).

See [SOURCE.md](SOURCE.md) for per-file provenance.

## License

[Apache-2.0](LICENSE)
