# Changelog

## [Unreleased]

### Added
- Adopted the `ycpss91255-lab/base` v0.43.0-rc9 subtree and generated project scaffolding (#22).
- Based the Dockerfile on NVIDIA's official `nvcr.io/nvidia/isaac-sim:6.2.0.1` image with `devel` and `devel-test` stages and no runtime stage (#22).
- Installed `pytest` and `pytest-cov` under `/isaac-sim/python.sh` in `devel-test` (#22). Running pytest with the `--cov-fail-under=80` gate is deferred to the package skeleton (#23).
- Added three Bats smoke tests, bringing the total to five (#22).
- Added the `isaac_ros_io` package with a minimal `attach(stage, robot_prim, config)` entry point, a root `plugin.toml`, and pytest unit tests with an 80% coverage gate in `devel-test` (#23).
- Added `isaac_ros_io.drive_mode` to classify joint control modes (position/velocity/effort/passive) from USD `DriveAPI` gains (#24).
- Added `isaac_ros_io.core_graph`. The `attach` entry point now builds the `/clock`, `/joint_states` and `/joint_command` OmniGraph from USD drive modes, with `core_io` config overrides (#25).
- Added `isaac_ros_io.sensors` to discover Camera / RTX LiDAR / IMU prims under the robot prim and build ROS 2 publish specs and OmniGraph publishers (`Image` + `CameraInfo` with RELIABLE QoS, `LaserScan` / `PointCloud2`, `Imu`), with the IMU graph leaving the deprecated `readGravity` input at its default (#26).
- Added Fast DDS profiles `config/fastdds.xml` (UDPv4 only) and `config/fastdds_tcp_server.xml` / `config/fastdds_tcp_client.xml` (TCPv4) with pytest checks of their transport settings (#27).
- The `attach` entry point now sets up sensor publishers from `isaac_ros_io.sensors` after the core I/O graph. The `sensors` config can disable publishers or override the namespace, topics, graph root, and default camera width. Unknown config keys are rejected, and a robot without sensors is only logged (#28).
- Added camera and IMU publish rates via `sensors.rates`, keyed by sensor name or kind, with optional `sensors.render_hz` and `sensors.physics_hz` source overrides. Camera image and info helpers use `frameSkipCount`, deprecated in Isaac Sim 6.2, to reduce topic frequency without editing USD. The replacement `omni:sensor:tickRate` requires editing the sensor prim and allows writers to republish stale frames. IMU rates above the render frequency use a physics-step trigger in the ONDEMAND pipeline. Attach warns when source limits or integer tick intervals prevent meeting the requested rate within tolerance. RTX LiDAR keeps its own rate, and `scanRateBaseHz` is informational only (#32).
- Added `test/integration/runner.py` with 60 Hz fixed time stepping, `test/integration/ros_receiver.py`, unit tests for argument parsing, Kit argument assembly, and receiver statistics, and a zh-TW guide for running the integration test (#29).

### Changed
- README (all four languages) documents features, built-in `/joint_command` wiring with attach-time warnings, known upstream issues, and the intended isaac integration flow with pending items (#30).
- Consolidated CI into `main.yaml` with a single required `ci-rollup` check and a `merge_group` trigger. Enabled `free_disk_space` and `disable_cache` for the Isaac Sim build (#22).
- Exposed Isaac Sim's bundled OpenUSD (`omni.usd.libs`) to pytest in `devel-test` so the drive-mode USD tests run instead of being skipped (#24).
- Copied `test/integration/` into `devel-test` for the unit tests (#29).
- Updated the integration runner to enable Newton warm start through `SimulationManager.enable_default_callbacks(enable_warm_start=True)` in place of the deprecated `enable_warm_start_callback`, with a unit test covering the run order (#29).
- Added `core_io.publish_every_n_steps` decimation via `IsaacSimulationGate` for `/clock` and `/joint_states` (#25).
- Wired `/joint_command` directly from Isaac Sim's built-in `ROS2SubscribeJointState` to `IsaacArticulationController`. At attach, warn about prismatic joints on non-metre stages, authored `maxJointVelocity` limits ignored by Newton, and passive joints (#31).

### Fixed
- Documented the UDP-only Fast DDS profile that restores ROS 2 communication between same-host containers using host networking, and applied it in the integration runner example (#45).
- Added an attach preflight that reports how to enable OmniGraph at Kit boot when its USD schema is missing, and corrected the manifest and seed comments about runtime enabling (#43).
- Apply `sensors.rates` kind keys only to sensors of that kind, even when another sensor has the same name (#32).
- Choose the closest achievable camera and IMU publish rates, comparing playback ticks and physics steps for IMUs and preferring playback when their errors tie (#32).
- Sensor rate planning reads the stage's physics rate without editing USD and falls back to 60 Hz when no usable rate is available (#32).
- Sensor rate planning selects the authored physics rate by active engine and uses defaults of 1000 Hz for Newton and 60 Hz for PhysX, with a warning recommending an explicit `sensors.physics_hz` when a default is used (#32).
- Enabled sensor setup warns before discovery when `sensors.render_hz` or `sensors.physics_hz` is set without `sensors.rates` (#32).
- Sensor topic overrides and default sensor topics are now rejected when they collide with configured core I/O topics (`/clock`, `/joint_states`, and `/joint_command` by default) (#28).
- Core I/O now enables the Newton tensor backend when needed so joint state reads and joint commands work under Newton (#25).
- Core I/O now targets the USD articulation root for joint state reads and commands while discovering joints throughout the robot prim subtree (#25).
- `/joint_states` publishes prismatic positions and velocities in SI via `stageMetersPerUnit` (#25).
- Core I/O now logs the exception when physics engine detection fails and warns that the Newton tensor backend may not be enabled (#25).
- Core I/O now discovers articulation roots, joint drive modes, and velocity limits through USD instance proxies and includes instanced prismatic joints in startup warnings (#25).

### Removed
- Removed the standalone `ci.yaml` workflow (#22).
- Removed the Python command relay, its `SimulationManager` `PHYSICS_PRE_STEP` callback, velocity clamping, and SI-to-stage unit conversion (#31).
