# Changelog

## [Unreleased]

### Added
- Adopted the `ycpss91255-lab/base` v0.43.0-rc9 subtree and generated project scaffolding (#22).
- Based the Dockerfile on NVIDIA's official `nvcr.io/nvidia/isaac-sim:6.2.0.1` image with `devel` and `devel-test` stages and no runtime stage (#22).
- Added `pytest` and `pytest-cov` for use through `/isaac-sim/python.sh` in `devel-test` (#22).
- Added three Bats smoke tests, bringing the total to five (#22).
- Added the `isaac_ros_io` package with a minimal `attach(stage, robot_prim, config)` entry point, a root `plugin.toml`, and pytest unit tests with an 80% coverage gate in `devel-test` (#23).
- Added `isaac_ros_io.drive_mode` to classify joint control modes (position/velocity/effort/passive) from USD `DriveAPI` gains (#24).
- Added `isaac_ros_io.core_graph`. The `attach` entry point now builds the `/clock`, `/joint_states` and `/joint_command` OmniGraph from USD drive modes, with `core_io` config overrides (#25).
- Added `test/integration/runner.py` with 60 Hz fixed time stepping, `test/integration/ros_receiver.py`, unit tests for argument parsing, Kit argument assembly, and receiver statistics, and a zh-TW guide for running the integration test (#29).

### Changed
- Consolidated CI into `main.yaml` with a single required `ci-rollup` check and a `merge_group` trigger. Enabled `free_disk_space` and `disable_cache` for the Isaac Sim build (#22).
- Exposed Isaac Sim's bundled OpenUSD (`omni.usd.libs`) to pytest in `devel-test` so the drive-mode USD tests run instead of being skipped (#24).
- Copied `test/integration/` into `devel-test` for the unit tests (#29).
- Updated the integration runner to enable Newton warm start through `SimulationManager.enable_default_callbacks(enable_warm_start=True)` in place of the deprecated `enable_warm_start_callback`, with a unit test covering the run order (#29).
- Added `core_io.publish_every_n_steps` decimation via `IsaacSimulationGate` for `/clock` and `/joint_states` (#25).
- Wired `/joint_command` directly from Isaac Sim's built-in `ROS2SubscribeJointState` to `IsaacArticulationController`. At attach, warn about prismatic joints on non-metre stages, authored `maxJointVelocity` limits ignored by Newton, and passive joints (#31).

### Fixed
- Core I/O now enables the Newton tensor backend when needed so joint state reads and joint commands work under Newton (#25).
- Core I/O now targets the USD articulation root for joint state reads and commands while discovering joints throughout the robot prim subtree (#25).
- `/joint_states` publishes prismatic positions and velocities in SI via `stageMetersPerUnit` (#25).
- Core I/O now logs the exception when physics engine detection fails and warns that the Newton tensor backend may not be enabled (#25).
- Core I/O now discovers articulation roots, joint drive modes, and velocity limits through USD instance proxies and includes instanced prismatic joints in startup warnings (#25).

### Removed
- Removed the standalone `ci.yaml` workflow (#22).
- Removed the Python command relay, its `SimulationManager` `PHYSICS_PRE_STEP` callback, velocity clamping, and SI-to-stage unit conversion (#31).
