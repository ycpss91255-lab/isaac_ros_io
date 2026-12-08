# Changelog

## [Unreleased]

### Added
- Adopted the `ycpss91255-lab/base` v0.43.0-rc9 subtree and generated project scaffolding (#22).
- Based the Dockerfile on NVIDIA's official `nvcr.io/nvidia/isaac-sim:6.2.0.1` image with `devel` and `devel-test` stages and no runtime stage (#22).
- Added `pytest` and `pytest-cov` for use through `/isaac-sim/python.sh` in `devel-test` (#22).
- Added three Bats smoke tests, bringing the total to five (#22).
- Added the `isaac_ros_io` package with a minimal `attach(stage, robot_prim, config)` entry point, a root `plugin.toml`, and pytest unit tests with an 80% coverage gate in `devel-test` (#23).
- Added `isaac_ros_io.drive_mode` to classify joint control modes (position/velocity/effort/passive) from USD `DriveAPI` gains (#24).
- Added `isaac_ros_io.core_graph`. The `attach` entry point now builds the `/clock`, `/joint_states` and `/joint_command` OmniGraph from USD drive modes, with `core_io` config overrides and velocity commands clamped to `physxJoint:maxJointVelocity` with a warning (#25).
- Added `isaac_ros_io.sensors` to discover Camera / RTX LiDAR / IMU prims under the robot prim and build ROS 2 publish specs and OmniGraph publishers (`Image` + `CameraInfo` with RELIABLE QoS, `LaserScan` / `PointCloud2`, `Imu`), with the IMU graph leaving the deprecated `readGravity` input at its default (#26).
- The `attach` entry point now sets up sensor publishers from `isaac_ros_io.sensors` after the core I/O graph. The `sensors` config can disable publishers or override the namespace, topics, graph root, and default camera width. Unknown config keys are rejected, and a robot without sensors is only logged (#28).

### Changed
- Documented the plugin's features, why it handles `/joint_command` instead of the built-in `ROS2SubscribeJointState` to `IsaacArticulationController` wiring, and the integration flow with isaac in all four READMEs (#30).
- Consolidated CI into `main.yaml` with a single required `ci-rollup` check and a `merge_group` trigger. Enabled `free_disk_space` and `disable_cache` for the Isaac Sim build (#22).
- Exposed Isaac Sim's bundled OpenUSD (`omni.usd.libs`) to pytest in `devel-test` so the drive-mode USD tests run instead of being skipped (#24).
- Added `core_io.publish_every_n_steps` decimation via `IsaacSimulationGate` for `/clock` and `/joint_states`, registered the relay through `SimulationManager` with `PHYSICS_PRE_STEP` for both PhysX and Newton, and converted prismatic velocity limits to m/s using the stage's `metersPerUnit` (#25).

### Fixed
- Sensor topic overrides and default sensor topics are now rejected when they collide with configured core I/O topics (`/clock`, `/joint_states`, and `/joint_command` by default) (#28).
- The relay now converts prismatic position and velocity commands from SI to stage units after clamping velocity in SI, fixing the 100× command error on centimetre stages. Efforts pass through unconverted, and `/joint_states` publishes prismatic positions and velocities in SI via `stageMetersPerUnit` (#25).

### Removed
- Removed the standalone `ci.yaml` workflow (#22).
