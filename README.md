# isaac_ros_io

ROS 2 I/O plugin for Isaac Sim. It owns all ROS 2 input and output of the
simulation: `/clock`, `/joint_states`, `/joint_command`, and sensors (camera, LiDAR, IMU), built from
OmniGraph nodes of `isaacsim.ros2.bridge`. The isaac repo itself does not
touch ROS; it calls this plugin before play.

Not to be confused with NVIDIA Isaac ROS (`isaac_ros_*`).

## Current Status

Pre-release. The development image and smoke tests are available. The code
under `seed/` is still the seed extracted from isaac
and is not runnable on its own. Targets and verification items:
[#3](https://github.com/ycpss91255-lab/isaac_ros_io/issues/3); plugin interface:
[#6](https://github.com/ycpss91255-lab/isaac_ros_io/issues/6).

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

## Fast DDS profiles

- `config/fastdds.xml` — Same host, including across containers. Uses UDPv4
  only with built-in transports (including SHM) disabled.
- `config/fastdds_tcp_server.xml` — Isaac publisher across networks. Listens on TCP port 42100.
- `config/fastdds_tcp_client.xml` — Remote subscriber. Connects to the server.
  Replace the site-specific address `10.2.23.83:42100` for your network.

Set `export FASTRTPS_DEFAULT_PROFILES_FILE=/absolute/path/to/config/<file>.xml`
in each process's environment before starting Isaac Sim and the ROS 2 nodes on the other side.
Isaac Sim's pre-Kit environment setup (`FASTRTPS_DEFAULT_PROFILES_FILE`,
`LD_LIBRARY_PATH`, `ROS_DISTRO`, etc.) is pending
[ycpss91255-lab/isaac#671](https://github.com/ycpss91255-lab/isaac/issues/671).

## Origin

Extracted from
[ycpss91255-lab/isaac @ c068e3a](https://github.com/ycpss91255-lab/isaac/tree/c068e3a)
per [issue #309](https://github.com/ycpss91255-lab/isaac/issues/309).
Renamed from `isaac_ros2` to `isaac_ros_io` in
[#4](https://github.com/ycpss91255-lab/isaac_ros_io/issues/4).

See [SOURCE.md](SOURCE.md) for per-file provenance.

## License

[Apache-2.0](LICENSE)
