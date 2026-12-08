# TEST.md

Smoke tests: **5 tests** total.

Build-time smoke specs run inside each Dockerfile `-test` stage. Specs live
under `test/bats/smoke/{shared,devel-test,runtime-test}/`; `shared/` runs on
every `-test` stage, the per-stage folders hold stage-specific assertions.
The figure above is the total `@test` count across all stage folders, kept
in sync with `grep -cE '^@test'` (base's `sync-doc-counts.sh` source of
truth) -- regenerate it when you add or remove specs.

## Smoke specs

### test/bats/smoke/shared/isaac_ros_io_env.bats (4)

| Test | Description |
|------|-------------|
| `entrypoint.sh is installed and executable` | Entrypoint present + executable |
| `bash is available on PATH` | bash resolvable on PATH |
| `base image is the official Isaac Sim 6.2.0.1 image` | Recorded base image matches the official NVIDIA image reference |
| `Isaac Sim python.sh is installed and executable` | Isaac Sim's bundled Python launcher is executable |

### test/bats/smoke/devel-test/isaac_ros_io_pytest.bats (1)

| Test | Description |
|------|-------------|
| `pytest and pytest-cov run under Isaac Sim python` | pytest reports its version and pytest-cov imports under Isaac Sim's bundled Python |

## pytest unit tests

The Dockerfile's `devel-test` stage runs the suite after the Bats smoke
tests using Isaac Sim's bundled Python (`/isaac-sim/python.sh`).
`pyproject.toml` sets `test/pytest` as the test path and adds `src` to
the Python import path. pytest-cov reports missing lines for
`isaac_ros_io` and enforces 80% coverage with `--cov-fail-under=80`.

### test/pytest/unit/test_plugin_toml.py

| Test | Description |
|------|-------------|
| `test_entry_point_resolves_to_callable` | Manifest entry points to the callable `isaac_ros_io:attach` |
| `test_kit_args_enable_required_extensions` | Kit arguments enable the Isaac Sim ROS 2 bridge and OmniGraph |

### test/pytest/unit/test_attach.py

| Test | Description |
|------|-------------|
| `test_attach_signature` | Entry point takes three required positional-or-keyword arguments |
| `test_attach_returns_none_and_logs_at_info` | Valid arguments produce an INFO log record and return `None` |
| `test_attach_accepts_non_dict_mapping` | Config accepts a read-only mapping |
| `test_attach_rejects_invalid_arguments` | Invalid arguments raise the expected exception and identify the offending argument or key |
| `test_import_does_not_load_host_or_runtime_modules` | Importing the package leaves `omni`, `pxr`, `rclpy`, and `isaac_devkit` unloaded |

### test/pytest/unit/test_sensors.py

| Test | Description |
|------|-------------|
| `test_import_does_not_load_simulator_dependencies` | Importing the module leaves simulator and ROS dependencies unloaded |
| `test_qos_profile_json` | QoS settings serialize to the bridge's JSON format |
| `test_topic_names` | Sensor kinds produce the expected topic suffixes under normalized namespaces |
| `test_build_specs` | Each kind produces the expected ROS message, topics, and helper settings |
| `test_build_specs_preserves_input_order_and_propagates_custom_qos` | Specs retain sensor order and use the supplied QoS profile |
| `test_build_specs_rejects_duplicate_topic_or_frame_id` | Duplicate topics or frames raise an error that identifies both prims |
| `test_build_specs_rejects_invalid_name` | Invalid sensor identifiers raise an error |
| `test_graph_node_type_constants` | Node type constants match the Isaac Sim node IDs |
| `test_camera_graph_edits` | RGB and depth graphs configure image and camera info publishers and reuse the authored depth product |
| `test_lidar_graph_edits` | LiDAR graphs configure scan or point cloud output and create the render product once |
| `test_imu_graph_edits` | The IMU graph connects motion readings and simulation time to the publisher and leaves the deprecated `readGravity` input unset |
| `test_apply_specs_edits_and_evaluates_each_graph_in_order` | Each graph is created and evaluated in spec order |
| `test_apply_specs_strips_trailing_slash_from_graph_root` | A trailing slash on the root does not duplicate the graph path separator |
| `test_apply_specs_rejects_relative_graph_root` | Relative graph roots raise an error |
| `test_apply_specs_empty_input_makes_no_controller_calls` | Empty input returns no graph paths and makes no controller calls |
| `test_discover_sensors_in_prim_range_order` | Discovery returns robot sensors in USD traversal order with the expected camera dimensions |
| `test_discover_sensors_ignores_render_product_without_depth_api` | A render product without the depth API leaves the camera classified as RGB |
| `test_discover_sensors_rounds_rgb_height` | The RGB height calculated from the aperture ratio is rounded to the nearest integer |
| `test_discover_sensors_first_depth_product_wins` | The first matching depth product in USD traversal order supplies the camera dimensions |
| `test_discover_sensors_uses_distinct_elevations_and_optional_scan_rate` | Repeated elevations count once and an unauthored scan rate is optional |
| `test_discover_sensors_requires_exact_camera_relationship_targets` | A depth product with multiple camera targets does not qualify |
| `test_discover_sensors_skips_depth_product_without_camera_relationship` | A depth product without a camera relationship leaves the camera classified as RGB |
| `test_discover_sensors_rejects_depth_product_without_authored_resolution` | An unauthored resolution raises an error that includes the product path |
| `test_discover_sensors_rejects_nonpositive_depth_resolution` | A zero width raises an error that includes the product path |
| `test_discover_sensors_rejects_invalid_robot_path` | A missing robot prim raises an error that includes its path |
| `test_discover_sensors_rejects_lidar_without_core_api` | A LiDAR prim without the generic core API raises an error |
| `test_discover_sensors_rejects_lidar_without_elevations` | Missing and empty LiDAR elevation arrays raise an error |
| `test_discover_sensors_rejects_nonpositive_aperture` | Zero and negative horizontal apertures and negative vertical apertures raise an error |
| `test_discover_sensors_rejects_invalid_default_width` | Nonpositive widths, booleans, and floats raise an error |
| `test_setup_sensor_publishers` | The setup workflow forwards discovery, namespace, graph root, and QoS options |
