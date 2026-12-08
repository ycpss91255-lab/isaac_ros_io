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
