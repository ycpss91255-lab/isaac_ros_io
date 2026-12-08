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
| `test_attach_calls_setup_once_and_retains_core_io` | Calls setup once with the original arguments, retains its result, and returns `None` |
| `test_attach_rejects_invalid_arguments` | Invalid arguments raise the expected exception and identify the offending argument or key before calling core I/O setup |
| `test_import_does_not_load_host_or_runtime_modules` | Importing the package, `core_graph`, and `drive_mode` leaves `omni`, `pxr`, `rclpy`, `isaac_devkit`, `isaacsim`, and `usdrt` unloaded |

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
