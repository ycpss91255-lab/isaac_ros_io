# Source

Seed code extracted from ycpss91255-lab/isaac @ c068e3a.

| Seed file | Origin |
|-----------|--------|
| seed/ros_io.py | framework/isaac_devkit/ros_io.py (full file, 395 lines) |
| seed/sensors_omnigraph.py | framework/isaac_devkit/sensors.py (full file, 756 lines; layer (b)+(c) OmniGraph + ROS 2 publish chains) |
| seed/driver.py | framework/isaac_devkit/driver.py (full file, 379 lines; contains rclpy init) |
| seed/config/fastdds.xml | config/ros2/fastdds.xml |
| seed/example/ | example/ros2/ (ROS 2 app packages: camera_subscriber, cmd_vel_publisher) |
| seed/test/test_ros_io.py | test/unit/pytest/test_ros_io.py |
| seed/test/test_sensor_setup.py | test/unit/pytest/test_sensor_setup.py |

This is seed code for the split described in ycpss91255-lab/isaac#309.
The code is NOT independently runnable yet -- it still depends on
isaac_devkit imports and Isaac Sim container. Refactoring to make it
standalone is the next step.

## Fast DDS profiles

TCP profiles copied from ycpss91255-lab/isaac @ 861a52e
(861a52e770e1dedce2ad4f7ce6574210d854f07a) with only the header comments
edited. The server's reference to Isaac's `ros2_cross_network.md`, which
is absent from this repository, now points to the "Fast DDS profiles"
section of `README.md`. The Isaac-specific "(nb)" host shorthand was
dropped from both files. XML elements are unchanged.

| File | Origin |
|------|--------|
| config/fastdds_tcp_client.xml | src/config/ros2/fastdds_tcp_client.xml |
| config/fastdds_tcp_server.xml | src/config/ros2/fastdds_tcp_server.xml |

`config/fastdds.xml` comes from `seed/config/fastdds.xml`. The rewritten
header comment removes the illegal `--` and replaces obsolete paths with
instructions to set the profile before Kit starts.

Isaac ADR-0015 points to this repository for these profiles.
