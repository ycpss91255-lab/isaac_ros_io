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
| `test_attach_calls_setup_once_and_retains_core_io` | Calls core setup once with the original arguments, retains its result, and returns `None` |
| `test_attach_rejects_invalid_arguments` | Invalid arguments raise the expected exception and identify the offending argument or key before schema preflight or graph setup |
| `test_require_omnigraph_schema_accepts_injected_registry` | A registered OmniGraph prim passes preflight with an injected registry and no access to `pxr` |
| `test_require_omnigraph_schema_lazily_loads_usd_registry` | The default preflight loads `pxr.Usd` on demand and queries the USD schema registry for `OmniGraph` |
| `test_attach_runs_schema_preflight_before_graph_setup` | Successful preflight precedes core and sensor setup, and attach retains both setup results |
| `test_attach_rejects_missing_schema_without_graph_setup_or_runtime_enable` | A missing OmniGraph definition raises with both Kit boot fixes and the IsaacLab issue reference, skips runtime extension imports and graph setup, and preserves existing module state |
| `test_attach_parses_sensors_then_sets_up_core_and_sensors` | Parses sensor options before core setup, forwards the same stage and robot prim along with the default reserved core topics to sensor setup, and retains the sensor specs |
| `test_attach_passes_configured_core_topics_to_sensor_setup` | Passes the configured absolute core topics to sensor setup after core setup and omits the clock when publishing is disabled |
| `test_attach_rejects_invalid_sensors_before_setup` | An unknown sensor option or a non-mapping sensors value raises before either setup call |
| `test_attach_passes_disabled_sensor_config_to_setup` | Sensor setup receives the parsed disabled flag after core setup |
| `test_attach_skips_sensor_setup_if_core_setup_raises` | A core setup failure propagates before sensor setup runs |
| `test_import_does_not_load_host_or_runtime_modules` | Importing the package, `core_graph`, `drive_mode`, and `sensor_io` leaves `omni`, `pxr`, `isaacsim`, `rclpy`, `isaac_devkit`, and `usdrt` unloaded |

### test/pytest/unit/test_core_graph.py

| Test | Description |
|------|-------------|
| `test_parse_defaults` | Missing or null core I/O settings use defaults, including `publish_every_n_steps=1`, and unrelated keys are ignored |
| `test_parse_overrides` | A read-only mapping can override all core I/O settings, including `publish_every_n_steps` |
| `test_parse_rejects_invalid_topics` | Invalid ROS 2 topic names identify the offending setting |
| `test_parse_rejects_invalid_options` | Rejects invalid triggers, queue sizes, clock flags, publish step counts, and graph paths with an error naming the invalid key |
| `test_parse_rejects_rate` | Rejects a rate override and names the key |
| `test_parse_rejects_non_mapping` | Rejects core I/O settings supplied as a non-mapping |
| `test_parse_rejects_duplicate_topics` | Requires three distinct topics |
| `test_core_topics_returns_absolute_names_in_order` | Returns the default topics in order, omits a disabled clock, and normalizes mixed absolute and relative topic names |
| `test_build_wheel_graph` | Checks both triggers, the four direct command connections, the robot path, and default publishing without a gate |
| `test_build_targets_explicit_articulation_root` | Targets the joint reader and articulation controller at the supplied root |
| `test_build_gates_publishers_by_step_count` | Checks both triggers with and without the clock. The gate decimates publishing while both command nodes run directly from the trigger |
| `test_build_mixed_graph_sorts_command_joints` | Sorts driven joints in the graph spec and leaves the controller's joint names connected to the subscriber |
| `test_build_omits_disabled_nodes` | Omits clock or command nodes and their wiring when disabled or unnecessary |
| `test_build_uses_configured_topics_queue_and_path` | Applies configured topics, queue sizes, and graph path to the spec |
| `test_build_rejects_invalid_robot_prim` | Rejects invalid robot prim paths |
| `test_build_rejects_invalid_articulation_root` | Rejects invalid articulation root paths and names the invalid argument |
| `test_apply_graph_edits_once` | Applies each pipeline stage in one edit, converts the target, and returns the edit result |
| `test_apply_graph_default_target_requires_usdrt` | Raises an import error before editing when the default target converter lacks `usdrt` |
| `test_core_graph_data_classes_are_frozen` | Config and graph spec reject field reassignment |
| `test_find_articulation_root_prefers_robot_prim` | Uses the robot prim when it and a descendant have ArticulationRootAPI |
| `test_find_articulation_root_finds_nested_root` | Finds a nested root when joints are in a sibling Physics scope |
| `test_find_articulation_root_descends_instance_proxies` | Returns the articulation root path under the robot instance |
| `test_find_articulation_root_rejects_missing_robot_prim` | Reports the missing robot prim path |
| `test_find_articulation_root_rejects_missing_api` | Raises an error when the robot subtree has no ArticulationRootAPI |
| `test_find_articulation_root_lists_multiple_roots` | Reports both paths when the robot subtree has two candidate roots |
| `test_velocity_limits_reads_finite_authored_limits_under_root` | Reads finite nonnegative authored limits for revolute and prismatic joints under the articulation root |
| `test_velocity_limits_rejects_invalid_root` | Rejects a missing articulation root |
| `test_joint_discovery_descends_instance_proxies` | Reads drive modes and the authored prismatic velocity limit from both the robot prim and the instance-proxy root |
| `test_setup_core_io_rejects_invalid_config_before_accessing_graph` | Rejects invalid settings before using the graph API |
| `test_startup_warnings_prismatic_stage_units` | Warns for prismatic joints on non-metre stages, lists only joints under the root in sorted order, and verifies USD stays unchanged |
| `test_startup_warnings_newton_authored_velocity_limits` | Warns only on Newton with finite authored limits and lists affected joints in sorted order |
| `test_resolve_physics_engine_warns_when_getter_fails` | Returns `None` and logs one warning with the exception text and Newton tensor backend hint |
| `test_resolve_physics_engine_returns_engine_without_warning` | Returns `newton` without logging a warning when the getter succeeds |
| `test_startup_warnings_handles_failing_engine_getter` | Logs the exception and Newton tensor backend hint when either engine getter fails and omits the Newton velocity warning for a wheel with an authored limit in the sibling Physics scope |
| `test_startup_warnings_passive_joints` | Lists passive joints in sorted order and explains they do not respond to command messages |
| `test_startup_warnings_order` | Returns the prismatic, Newton, and passive warnings for joints in the sibling Physics scope in that order |
| `test_setup_core_io_checks_newton_tensors` | Enables Newton tensors before applying the graph when needed, skips an already enabled extension, PhysX, and an unknown engine, and raises an error if enabling fails |
| `test_setup_core_io_applies_graph_and_logs_warnings` | Resolves Newton once with either engine getter, checks the Newton tensors extension, installs the graph with the nested articulation root, logs its path, logs and returns warnings for sibling Physics joints, and registers no callback |
| `test_setup_core_io_targets_instanced_articulation` | Targets the instance-proxy root for reading and control, discovers the driven joints, connects ROS joint commands, and warns about prismatic stage units |
| `test_setup_core_io_warns_for_prismatic_joint_in_sibling_scope` | Reports a prismatic joint in the sibling Physics scope during setup on a non-metre stage |

### test/pytest/unit/test_sensors.py

| Test | Description |
|------|-------------|
| `test_import_does_not_load_simulator_dependencies` | Importing the module leaves simulator and ROS dependencies unloaded |
| `test_qos_profile_json` | QoS settings serialize to the bridge's JSON format |
| `test_plan_rate_defaults_to_every_playback_tick` | Every sensor kind defaults to playback tick with no requested rate |
| `test_plan_rate_selects_trigger_and_step` | Compares playback and physics for IMUs, favors playback on ties, and accepts exactly 5% rate error |
| `test_plan_rate_warns_when_requested_rate_cannot_be_met` | Warns about source rates below the request and errors above 5%, including a 24 Hz camera that achieves 20 Hz with step 3 |
| `test_plan_rate_warning_names_each_limiting_rate` | Checks limiting source names and Hz values for both IMU trigger choices and both camera kinds, with a physics-step configuration hint when physics limits the IMU rate |
| `test_plan_rate_rejects_lidar_publish_rate` | Both RTX LiDAR kinds reject requested publish rates |
| `test_topic_names` | Sensor kinds produce the expected topic suffixes under normalized namespaces |
| `test_build_specs` | Each kind produces the expected ROS message, topics, and helper settings |
| `test_build_specs_preserves_input_order_and_propagates_custom_qos` | Specs retain sensor order and use the supplied QoS profile |
| `test_build_specs_rejects_duplicate_topic_or_frame_id` | Duplicate topics or frames raise an error that identifies both prims |
| `test_build_specs_rejects_invalid_name` | Invalid sensor identifiers raise an error |
| `test_graph_node_type_constants` | Node type constants match the Isaac Sim node IDs |
| `test_camera_graph_edits` | RGB and depth graphs configure image and camera info publishers, reuse the authored depth product, and set frame skip counts on both helpers when needed |
| `test_lidar_graph_edits` | LiDAR graphs configure scan or point cloud output and create the render product once regardless of the informational scan rate |
| `test_imu_graph_edits` | The IMU graph connects motion readings and simulation time to the publisher and leaves the deprecated `readGravity` input unset |
| `test_rated_imu_graph_edits` | Rated IMU graphs connect playback or physics triggers directly or through a gate |
| `test_apply_specs_edits_and_evaluates_each_graph_in_order` | Graphs are created and evaluated in spec order with SIMULATION or ONDEMAND selected by the trigger |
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

### test/pytest/unit/test_sensor_io.py

| Test | Description |
| --- | --- |
| `test_parse_sensor_config_defaults` | Missing, null, and empty sensor sections use the defaults |
| `test_parse_sensor_config_accepts_read_only_overrides` | Read-only sensor and topic mappings accept publisher overrides |
| `test_parse_sensor_config_accepts_and_copies_rates` | Name and kind rates are copied to a read-only mapping and source overrides are retained |
| `test_parse_sensor_config_rejects_invalid_hz` | Publish and source rates reject booleans, nonfinite and nonpositive numbers, and strings |
| `test_parse_sensor_config_rejects_invalid_rate_mapping` | Rate overrides require a mapping with identifier keys and concrete rates |
| `test_parse_sensor_config_rejects_lidar_kind_rate` | Both LiDAR kind keys are rejected with an explanation that RTX controls the rate |
| `test_parse_sensor_config_rejects_non_mapping` | A non-mapping sensor section raises a type error mentioning sensors |
| `test_parse_sensor_config_names_unknown_key` | An unknown option raises a value error naming the key |
| `test_parse_sensor_config_rejects_invalid_fields` | Invalid enabled flags, namespaces, prim paths, and widths raise value errors |
| `test_parse_sensor_config_rejects_non_mapping_topics` | Topic overrides must be a mapping |
| `test_parse_sensor_config_rejects_invalid_sensor_names` | Topic override keys must be sensor identifiers |
| `test_parse_sensor_config_names_sensor_with_invalid_topic` | An invalid ROS topic raises a value error naming the sensor |
| `test_sensor_io_config_is_frozen` | Assigning to a config field raises a frozen-instance error |
| `test_apply_topic_overrides_preserves_order_and_derives_camera_info` | Camera overrides derive sibling camera-info topics, IMU overrides change only the data topic, and untouched specs retain their position and contents |
| `test_apply_topic_overrides_rejects_unknown_sensor` | An unmatched override raises a value error naming the sensor |
| `test_apply_topic_overrides_rejects_duplicate_topics` | Topic collisions involving data or camera-info publishers raise a value error naming the duplicate |
| `test_apply_topic_overrides_rejects_reserved_topics` | Collisions involving an overridden data topic, a derived camera-info topic, or a default data topic raise a value error identifying the core I/O topic and sensor prim path |
| `test_apply_topic_overrides_accepts_noncolliding_reserved_topics` | Reserved core topics that do not collide produce the same specs as an empty reservation list |
| `test_setup_sensor_io_rejects_reserved_topic_before_applying` | Sensor setup forwards reserved topics and raises on a collision before applying publisher specs |
| `test_setup_sensor_io_disabled_skips_discovery` | Disabled setup logs at INFO and returns an empty list without discovery or a warning about source rate overrides |
| `test_setup_sensor_io_logs_empty_discovery_without_applying` | Empty discovery logs the robot prim at INFO and skips graph creation even with topic overrides |
| `test_setup_sensor_io_applies_overrides_and_uses_supplied_logger` | Setup forwards discovery and graph options, applies overridden specs, and logs the publisher count and topics through the supplied logger |
| `test_setup_sensor_io_camera_kind_rate_ignores_lidar_named_camera` | A 30 Hz camera kind rate applies to the front camera while a LiDAR named `camera` keeps its default trigger and no publish rate override |
| `test_setup_sensor_io_imu_kind_rate_ignores_camera_named_imu` | A 100 Hz IMU kind rate applies to `imu_link` and leaves the camera named `imu` without a publish rate override |
| `test_setup_sensor_io_name_rate_takes_precedence_over_kind_rate` | The front camera uses its 30 Hz name override while the rear camera uses the 15 Hz camera kind rate |
| `test_setup_sensor_io_rejects_invalid_rate_overrides` | A rate key for an unknown sensor and a rate key naming the discovered LiDAR raise their respective errors before graph creation |
| `test_setup_sensor_io_resolves_rates_and_logs_plan` | Name overrides take precedence over kind rates, injected providers supply live rates without querying the engine, and plans are logged at INFO |
| `test_setup_sensor_io_uses_configured_rates_and_logs_planning_warning` | Configured source rates bypass rate and engine providers, and a 24 Hz camera request logs a 20 Hz estimate |
| `test_setup_sensor_io_warns_and_falls_back_to_60_hz` | Failed or nonpositive render and physics queries log the fallback and use 60 Hz |
| `test_setup_sensor_io_uses_physics_for_imu_below_render_rate` | Injected render and physics rates of 60 Hz and 200 Hz produce a physics trigger with step 4 for a 50 Hz IMU |
| `test_stage_physics_hz_reads_scene_rate` | Selects the authored rate by active engine when both rates are present, supports Newton's fallback to the PhysX rate, and infers the engine from the scene without warning when a rate is authored |
| `test_stage_physics_hz_warns_when_using_default` | Missing scenes or applicable rates use the engine default, including 60 Hz when PhysX ignores an authored Newton rate, and log one warning through the supplied logger naming the rate, engine, and `sensors.physics_hz` |
| `test_stage_physics_hz_uses_first_scene_in_traversal_order` | Uses the first physics scene in stage traversal order |
| `test_stage_physics_hz_rejects_invalid_authored_rate` | Raises ValueError when the authored Newton rate is zero, negative, or nonfinite even with a valid PhysX rate |
| `test_physics_rate_queries_leave_usd_layers_unchanged` | Direct rate queries and IMU setup preserve the root and session layers when Newton or an unknown engine has no scene or a bare scene, and when PhysX has an authored rate |
| `test_setup_sensor_io_uses_simulation_manager_engine_for_stage_rate` | The active Newton engine selects the authored 1000 Hz rate on a PhysX scene and plans a 250 Hz IMU at physics step 4 without calling `get_physics_dt` |
| `test_setup_sensor_io_plans_imu_from_newton_scene` | An authored 1000 Hz Newton scene plans a 250 Hz IMU at physics step 4 whether the injected engine provider returns Newton or raises |
| `test_setup_sensor_io_warns_and_uses_60_hz_without_scene` | A stage without a physics scene and with an unknown engine plans the IMU rate using 60 Hz and logs one warning recommending `sensors.physics_hz` |
| `test_setup_sensor_io_warns_and_uses_60_hz_with_invalid_scene_rate` | An invalid authored Newton rate logs the physics query failure and plans the IMU rate using 60 Hz |
| `test_setup_sensor_io_warns_about_source_overrides_without_rates` | Render and physics overrides set individually or together produce one warning naming the set keys and `sensors.rates` before discovery, even on a stage without sensors, and leave the resulting specs unchanged |
| `test_setup_sensor_io_with_rates_does_not_warn_about_source_overrides` | Source overrides produce no warning when publish rates are configured |
| `test_setup_sensor_io_without_rates_skips_rate_providers` | Default specs are applied without querying source frequencies or the active engine or logging a warning |
| `test_import_does_not_load_simulator_dependencies` | Importing `sensor_io` leaves simulator and ROS dependencies unloaded |

### test/pytest/unit/test_fastdds_profiles.py

| Test | Description |
|------|-------------|
| `test_profile_exists_and_parses` | Each profile exists and parses with the Fast DDS XML namespace |
| `test_default_participant_uses_declared_transports` | Each default participant disables built-in transports and uses declared transport IDs |
| `test_declared_transport_types` | The UDP profile declares one UDPv4 transport and the TCP profiles declare TCPv4 transports |
| `test_udp_profile_has_no_tcp_fields` | The UDP profile has neither listening ports nor an initial peer list |
| `test_tcp_server_listening_port` | The TCP server profile declares a valid listening port |
| `test_tcp_client_initial_peer` | The TCP client profile specifies an initial peer with a valid IPv4 address and physical port |
| `test_tcp_client_connects_to_server_listening_port` | The TCP client's physical port matches the server's listening port |

### test/pytest/unit/test_integration_runner.py

| Test | Description |
|------|-------------|
| `test_parse_args_defaults` | Checks required arguments and runner defaults |
| `test_parse_args_overrides` | Applies custom engine, timing, headless, manifest, and Kit options |
| `test_parse_args_accepts_usd_url` | Accepts a remote USD URL |
| `test_parse_args_errors` | Exits with code 2 for missing or invalid arguments |
| `test_load_repo_plugin_kit_args` | Reads the ROS 2 bridge and OmniGraph flags from the manifest |
| `test_load_plugin_kit_args_missing_key` | Uses an empty list when the manifest omits Kit arguments |
| `test_load_plugin_kit_args_rejects_non_string` | Rejects non-string Kit arguments |
| `test_runner_constants` | Checks engine choices, repository root, and exit codes |
| `test_engine_kit_args` | Selects the engine and enables the Newton extension when needed |
| `test_engine_kit_args_rejects_unknown_engine` | Rejects an unsupported engine and names it |
| `test_build_kit_args_preserves_order_and_inputs` | Combines engine, manifest, and CLI arguments in order without mutating inputs |
| `test_simulation_app_config_copies_kit_args` | Sets headless mode and copies Kit arguments |
| `test_play_settings_default` | Checks the exact settings for rate-limited, fixed-step playback at 60 Hz |
| `test_play_settings_custom_rate` | Sets the playback rate limit to 30 Hz |
| `test_play_settings_rejects_invalid_rate` | Rejects zero, negative integers, floats, booleans, and strings with a ValueError naming `rate_hz` |
| `test_apply_play_settings_sets_each_value_in_order` | Records a set call for each setting in dictionary order |
| `test_attach_config_resolves_relative_usd` | Resolves a relative USD path for attach |
| `test_attach_config_preserves_usd_url` | Preserves the remote USD URL for attach |
| `test_wall_timeout` | Applies the default wall timeout formula or an explicit override |
| `test_loop_state` | Classifies progress and gives completion priority over timeout |
| `test_format_status` | Formats a single prefixed JSON line with sorted keys |
| `test_run_playback_order[newton]` | Starts the app, attaches the robot, enables warm start through the default callback API, applies all playback settings, plays, steps, and closes with code 0 in order |
| `test_run_playback_order[physx]` | Starts the app, attaches the robot, applies all playback settings, plays, steps, and closes with code 0 in order without enabling warm start |
| `test_import_does_not_load_host_or_runtime_modules` | Imports the runner without loading simulation or ROS modules |

### test/pytest/unit/test_ros_receiver.py

| Test | Description |
|------|-------------|
| `test_stamp_to_sec` | Converts seconds and nanoseconds to fractional seconds |
| `test_rate_hz_without_positive_span` | Returns no rate for a missing or zero sample span |
| `test_rate_hz` | Computes the sample rate from the first and last times |
| `test_topic_stats_empty` | Reports zero messages and empty statistics |
| `test_topic_stats_without_stamps` | Computes the wall rate when messages have no stamps |
| `test_topic_stats_joint_names_and_non_monotonic_stamps` | Collects sorted unique joint names and counts backward stamps |
| `test_parse_args_defaults` | Checks receiver duration, topic, and strict-mode defaults |
| `test_parse_args_overrides` | Applies a custom duration, topics, and strict mode |
| `test_parse_args_rejects_zero_seconds` | Exits with code 2 for a zero duration |
| `test_build_report` | Builds a JSON-serializable report keyed by topic |
| `test_exit_code` | Requires received messages in strict mode |
| `test_import_does_not_load_ros_modules` | Imports the receiver without loading ROS modules |
