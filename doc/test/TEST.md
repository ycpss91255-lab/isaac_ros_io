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
| `test_build_wheel_graph` | Checks node types, exact wiring, values, and targets for both triggers and verifies the default publish step count adds no gate |
| `test_build_gates_publishers_by_step_count` | Checks both triggers with and without the clock and verifies that the gate drives publishing every three steps while commands retain the raw trigger |
| `test_build_mixed_graph_sorts_command_joints` | Sorts driven joints and excludes passive joints from commands |
| `test_build_omits_disabled_nodes` | Omits clock or command nodes and their wiring when disabled or unnecessary |
| `test_build_uses_configured_topics_queue_and_path` | Applies configured topics, queue sizes, and graph path to the spec |
| `test_build_rejects_invalid_robot_prim` | Rejects invalid robot prim paths |
| `test_apply_graph_edits_once` | Applies each pipeline stage in one edit, converts the target, and returns the edit result |
| `test_apply_graph_default_target_requires_usdrt` | Raises an import error before editing when the default target converter lacks `usdrt` |
| `test_build_command_routes_modes_and_aligns_to_controller_order` | Routes fields by joint mode, aligns them to controller order, and records ignored joints |
| `test_build_command_preserves_missing_and_nan_samples` | Leaves missing or NaN targets unchanged |
| `test_build_command_rejects_mismatched_length` | Rejects a command field with a mismatched length and names the field |
| `test_build_command_rejects_duplicate_names` | Rejects duplicate joint names in one message |
| `test_build_command_clamps_velocity` | Checks signed, zero, exact, missing, and infinite velocity cases |
| `test_build_command_converts_prismatic_targets_after_clamping` | Clamps prismatic velocity in SI, converts prismatic position and velocity to stage units, and preserves revolute velocity, effort, NaN, and SI clamp records |
| `test_core_graph_data_classes_are_frozen` | Config, graph spec, and command result reject field reassignment |
| `test_relay_does_not_write_before_first_message` | Empty or None subscriber joint names leave controller inputs untouched |
| `test_relay_reads_subscriber_outputs_and_writes_controller_inputs` | Relays aligned values and writes empty lists for unused fields, including a None subscriber output |
| `test_relay_warns_and_skips_malformed_message` | Logs a warning and skips writes for an invalid message |
| `test_relay_warns_again_only_when_clamped_command_changes` | Suppresses repeated clamp warnings for held commands |
| `test_relay_warns_again_after_unclamped_command` | Warns twice when the same over-limit command returns after an in-range command and once when the over-limit command is held |
| `test_relay_warns_once_per_ignored_joint` | Warns once per passive or unknown joint |
| `test_velocity_limits_reads_finite_authored_limits_under_root` | Reads valid authored limits in the articulation subtree at one meter per stage unit and converts revolute limits to radians per second |
| `test_velocity_limits_converts_prismatic_limits_to_meters` | Converts prismatic limits to meters per second on a centimeter stage and checks revolute limits still convert from degrees to radians per second |
| `test_velocity_limits_rejects_invalid_root` | Rejects a missing articulation root |
| `test_stage_unit_scales_maps_prismatic_joints_to_stage_units` | Maps prismatic joints in the articulation subtree to stage units per meter and rejects a missing root |
| `test_setup_core_io_applies_graph_and_retains_subscription` | Applies the graph, registers the relay, retains the subscription, and logs the setup |
| `test_setup_core_io_writes_prismatic_commands_in_stage_units` | Writes mixed prismatic and revolute commands in controller order on a centimeter stage and reports clamped velocity in SI |
| `test_setup_core_io_registers_pre_step_callback_by_default` | Registers the relay with `SimulationManager` for `PHYSICS_PRE_STEP`, retains the callback ID, and writes wheel commands when invoked with a step duration and context |
| `test_setup_core_io_skips_subscription_for_all_passive_joints` | Builds a publisher-only graph for an all-passive articulation |
| `test_setup_core_io_rejects_invalid_config_before_accessing_graph` | Rejects invalid settings before using the graph API |
