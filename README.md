# isaac_ros_io

ROS 2 I/O plugin for Isaac Sim. It owns all ROS 2 input and output of the
simulation, wiring `/clock`, `/joint_states`, `/joint_command`, and sensor I/O
(camera, LiDAR, IMU) through OmniGraph nodes of `isaacsim.ros2.bridge`.
The isaac host calls this plugin before play.

Not to be confused with NVIDIA Isaac ROS (`isaac_ros_*`).

## Features

- **Native Isaac Sim ROS 2 bridge.** All ROS 2 topics use OmniGraph nodes
  from `isaacsim.ros2.bridge`. The plugin neither loads `rclpy` inside Kit
  nor implements a separate ROS node.
- **Additive output.** isaac's Python output API is always available.
  Attaching this plugin adds ROS output. The intended way to select ROS
  output at image build time is to list the plugin in isaac's `[plugins]`.
  This is pending
  [isaac#433](https://github.com/ycpss91255-lab/isaac/issues/433) and
  [base#2021](https://github.com/ycpss91255-lab/base/issues/2021).
  The runtime switch `ISAAC_OUTPUT_MODE` was removed in
  [isaac#597](https://github.com/ycpss91255-lab/isaac/issues/597).
- **ROS stays on the plugin side.** isaac itself carries no ROS code or
  configuration. Topics and QoS live in this repository, which also owns the
  DDS profile and ROS environment configuration. The integration contract is
  limited to `ISAAC_IO_PLUGIN` (`attach(stage, robot_prim, config)`) and
  `plugin.toml`. The Fast DDS profiles are in `config/` (see
  [Fast DDS profiles](#fast-dds-profiles)).
  `plugin.toml` does not yet have an `[env]` table (see
  [isaac#433](https://github.com/ycpss91255-lab/isaac/issues/433) and
  [isaac#671](https://github.com/ycpss91255-lab/isaac/issues/671)).

## Joint commands

`/joint_command` uses Isaac Sim's built-in `ROS2SubscribeJointState` →
`IsaacArticulationController` wiring. Commands pass through unchanged. The
plugin does not filter, clamp, or convert them. OmniGraph omits the command subscriber
and articulation controller nodes when there are no non-passive joints.

For the following conditions, the plugin only logs warnings at attach.
It detects the active physics engine once, at attach.

- If the stage has `metersPerUnit` different from 1 (using a numeric closeness
  check) and the articulation has prismatic joints,
  `IsaacArticulationController` appears to apply prismatic position and velocity
  targets in stage units. `/joint_states` is published in SI.
- If Newton is active and joints have a finite, nonnegative
  `physxJoint:maxJointVelocity` authored in USD, Newton appears not to apply
  the limit. PhysX applies it.
- Passive joints have no `DriveAPI` and do not respond to `/joint_command`.

The driver must send only the field (`position`, `velocity`, or `effort`)
that matches each joint's USD drive mode and skip passive joints.
On non-metre stages, drivers must send prismatic position and velocity targets
in stage units. On non-SI stages, drivers must send effort in stage force and
torque units.

## Known upstream issues

1. `IsaacArticulationController` applies prismatic joint position and velocity
   commands in stage units, although its documentation specifies m and m/s.
   With `metersPerUnit = 0.01`, a 0.5 m/s command is applied as 0.005 m/s,
   and a 0.3 m command as 0.003 m. This occurs on both PhysX and Newton.
   NVIDIA confirmed that the documentation and code disagree on prismatic
   joint units and said they will fix the discrepancy.
   Use metre stages (`metersPerUnit = 1`).
   ([#54](https://github.com/ycpss91255-lab/isaac_physics_test/issues/54),
   [IsaacSim#977](https://github.com/isaac-sim/IsaacSim/issues/977))
2. Newton does not apply the authored `maxJointVelocity`. Newton reads the
   12.56 rad/s limit from USD, but a 20 rad/s command settles at 20.00 rad/s
   on Newton and 12.56 rad/s on PhysX.
   NVIDIA reproduced the issue and confirmed that Newton's MuJoCo solver does
   not support `joint_velocity_limit`. NVIDIA will document this limitation
   and add a warning. Whether to enforce the limit remains undecided. PhysX
   clamps silently.
   As an interim workaround on Newton, limit velocity commands in your
   controller or driver, or use the drive's effort limit or damping. Do not
   rely on `maxJointVelocity` on Newton.
   ([#55](https://github.com/ycpss91255-lab/isaac_physics_test/issues/55),
   [IsaacSim#978](https://github.com/isaac-sim/IsaacSim/issues/978))
3. OmniGraph extensions must be enabled at Kit boot. Runtime enabling leaves
   the OmniGraph USD schema unregistered in the USD schema registry, so graph creation fails.
   NVIDIA closed the upstream report as won't fix. Isaac Lab deprecates the Kit path in 3.1 and removes it in 3.2.
   `plugin.toml` already enables the extensions at boot. If the schema is missing, `attach` stops before graph setup with an error that explains how to fix it.
   ([IsaacLab#9133](https://github.com/isaac-sim/IsaacLab/issues/9133),
   [#43](https://github.com/ycpss91255-lab/isaac_ros_io/issues/43))

Issues 1 and 2 were reproduced with minimal repros and reported upstream, and NVIDIA confirmed both.
Verification is documented in the linked isaac_physics_test issues.
For issues 1 and 2, the plugin keeps the built-in wiring and only warns.
This decision is recorded in [#31](https://github.com/ycpss91255-lab/isaac_ros_io/issues/31).

## Integration with isaac

The diagram shows the intended integration flow for an image that includes
the plugin.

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

The following work is pending on the isaac and base sides.

- Install the plugin by tag at image build time on the isaac side.
  [isaac#433](https://github.com/ycpss91255-lab/isaac/issues/433)
- Install the plugin by tag at image build time on the base template side.
  [base#2021](https://github.com/ycpss91255-lab/base/issues/2021)
- Read `kit_args` and the entry point from `plugin.toml`. The import path is
  under discussion in the same issue.
  [isaac#670](https://github.com/ycpss91255-lab/isaac/issues/670)
- Apply the plugin's environment variables before Kit boots.
  [isaac#671](https://github.com/ycpss91255-lab/isaac/issues/671)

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

## Development

The development image uses NVIDIA's official `nvcr.io/nvidia/isaac-sim:6.2.0.1`
image through the `ycpss91255-lab/base` template. Run `just docker build` to
build the image, or `just docker build test` to build and run the smoke tests.

For GPU integration test instructions, see [doc/integration/RUNNER.md](doc/integration/RUNNER.md) (zh-TW).

## Fast DDS profiles

- `config/fastdds.xml` — Same host, including across containers. Uses UDPv4
  only with built-in transports (including SHM) disabled.
- `config/fastdds_tcp_server.xml` — Isaac publisher across networks. Listens on TCP port 42100.
- `config/fastdds_tcp_client.xml` — Remote subscriber. Connects to the server.
  Replace the site-specific address `10.2.23.83:42100` for your network.

With host networking on the same machine and default Fast DDS settings,
Isaac Sim and ROS 2 containers exchange no data in either direction. Fast DDS
selects shared-memory (SHM) transport, but the containers do not share
`/dev/shm`. Topics still appear in `ros2 topic list`, and neither side logs
an error. [#45](https://github.com/ycpss91255-lab/isaac_ros_io/issues/45)

Set `FASTRTPS_DEFAULT_PROFILES_FILE` to the absolute path to
`config/fastdds.xml` in the Isaac Sim process environment before Kit starts.
This enables UDP communication in both directions with an unmodified ROS 2
peer. If you cannot change the Isaac Sim launch, set the variable on the ROS 2
side before starting its nodes.

Avoid `--ipc=host`. Stale `carb-RStringInternals-*` segments in the host's
`/dev/shm` can abort Kit at startup. Even with shared `/dev/shm`, segment
permissions can prevent Isaac Sim from reading SHM segments owned by another UID.

For TCP, set `FASTRTPS_DEFAULT_PROFILES_FILE` to the absolute path to the
corresponding server or client profile in each process's environment before
starting Isaac Sim and the ROS 2 nodes.

The plugin will set the UDP profile through the `[env]` table in
`plugin.toml` once pre-Kit environment setup is supported.
[isaac#671](https://github.com/ycpss91255-lab/isaac/issues/671)

## Origin

Extracted from
[ycpss91255-lab/isaac @ c068e3a](https://github.com/ycpss91255-lab/isaac/tree/c068e3a)
per [issue #309](https://github.com/ycpss91255-lab/isaac/issues/309).
Renamed from `isaac_ros2` to `isaac_ros_io` in
[#4](https://github.com/ycpss91255-lab/isaac_ros_io/issues/4).

See [SOURCE.md](SOURCE.md) for per-file provenance.

## License

[Apache-2.0](LICENSE)
