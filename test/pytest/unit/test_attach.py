import builtins
import inspect
import logging
import os
import re
import subprocess
import sys
from pathlib import Path
from types import MappingProxyType, ModuleType, SimpleNamespace

import pytest


@pytest.fixture
def attach():
    from isaac_ros_io import attach

    return attach


@pytest.fixture
def graph_setup_recorder(monkeypatch):
    import isaac_ros_io
    import isaac_ros_io.core_graph
    import isaac_ros_io.sensor_io

    calls = []
    core_result = object()
    sensor_specs = []

    def setup_core(stage, robot_prim, config):
        calls.append(("core", stage, robot_prim, config))
        return core_result

    def setup_sensors(stage, robot_prim, config, *, reserved_topics=()):
        calls.append(("sensors", stage, robot_prim, config, reserved_topics))
        return sensor_specs

    monkeypatch.setattr(isaac_ros_io, "_core_io", None, raising=False)
    monkeypatch.setattr(isaac_ros_io, "_sensor_specs", None, raising=False)
    monkeypatch.setattr(isaac_ros_io.core_graph, "setup_core_io", setup_core)
    monkeypatch.setattr(isaac_ros_io.sensor_io, "setup_sensor_io", setup_sensors)
    return calls, core_result, sensor_specs


@pytest.fixture
def setup_recorder(monkeypatch, graph_setup_recorder):
    import isaac_ros_io

    monkeypatch.setattr(isaac_ros_io, "_require_omnigraph_schema", lambda: None, raising=False)
    return graph_setup_recorder


@pytest.fixture
def fake_usd_registry(monkeypatch):
    def install(prim_definition):
        queries = []

        def find_concrete_prim_definition(name):
            queries.append(name)
            return prim_definition

        registry = SimpleNamespace(FindConcretePrimDefinition=find_concrete_prim_definition)
        pxr = ModuleType("pxr")
        pxr.Usd = SimpleNamespace(SchemaRegistry=lambda: registry)
        monkeypatch.setitem(sys.modules, "pxr", pxr)
        return queries

    return install


@pytest.fixture
def valid_arguments():
    return {
        "stage": object(),
        "robot_prim": "/World/robot",
        "config": {"usd_path": "/abs/robot.usd", "robot_prim": "/World/robot"},
    }


def test_attach_signature(attach):
    parameters = inspect.signature(attach).parameters

    assert tuple(parameters) == ("stage", "robot_prim", "config")
    for parameter in parameters.values():
        assert parameter.kind is inspect.Parameter.POSITIONAL_OR_KEYWORD
        assert parameter.default is inspect.Parameter.empty


def test_attach_returns_none_and_logs_at_info(attach, valid_arguments, caplog, setup_recorder):
    with caplog.at_level(logging.INFO, logger="isaac_ros_io"):
        assert attach(**valid_arguments) is None

    assert any(
        record.name == "isaac_ros_io" and record.levelno == logging.INFO
        for record in caplog.records
    )


def test_attach_accepts_non_dict_mapping(attach, valid_arguments, setup_recorder):
    valid_arguments["config"] = MappingProxyType(valid_arguments["config"])

    assert attach(**valid_arguments) is None


def test_attach_calls_setup_once_and_retains_core_io(attach, valid_arguments, setup_recorder):
    import isaac_ros_io

    calls, result, _ = setup_recorder

    assert attach(**valid_arguments) is None

    [(stage, robot_prim, config)] = [args for kind, *args in calls if kind == "core"]
    assert stage is valid_arguments["stage"]
    assert robot_prim == valid_arguments["robot_prim"]
    assert config is valid_arguments["config"]
    assert isaac_ros_io._core_io is result


@pytest.mark.parametrize(
    ("argument", "value", "error", "error_name"),
    [
        ("stage", None, ValueError, "stage"),
        ("robot_prim", 123, TypeError, "robot_prim"),
        ("robot_prim", None, TypeError, "robot_prim"),
        ("robot_prim", "", ValueError, "robot_prim"),
        ("config", None, TypeError, "config"),
        ("config", [], TypeError, "config"),
        ("config", {"robot_prim": "/World/robot"}, ValueError, "usd_path"),
        ("config", {"usd_path": "/abs/robot.usd"}, ValueError, "robot_prim"),
    ],
)
def test_attach_rejects_invalid_arguments(
    attach, valid_arguments, argument, value, error, error_name, setup_recorder, monkeypatch
):
    import isaac_ros_io

    def unexpected_preflight():
        pytest.fail("Schema preflight ran before argument validation")

    monkeypatch.setattr(isaac_ros_io, "_require_omnigraph_schema", unexpected_preflight)
    valid_arguments[argument] = value
    message_pattern = rf"(?s)\A(?=.*isaac_ros_io\.attach)(?=.*\b{re.escape(error_name)}\b)"

    with pytest.raises(error, match=message_pattern):
        attach(**valid_arguments)

    calls, _, _ = setup_recorder
    assert calls == []


def test_require_omnigraph_schema_accepts_injected_registry(monkeypatch):
    import isaac_ros_io

    queries = []

    def find_concrete_prim_definition(name):
        queries.append(name)
        return object()

    registry = SimpleNamespace(FindConcretePrimDefinition=find_concrete_prim_definition)
    monkeypatch.setitem(sys.modules, "pxr", None)

    isaac_ros_io._require_omnigraph_schema(schema_registry=registry)

    assert queries == ["OmniGraph"]


def test_require_omnigraph_schema_lazily_loads_usd_registry(fake_usd_registry):
    import isaac_ros_io

    queries = fake_usd_registry(object())

    isaac_ros_io._require_omnigraph_schema()

    assert queries == ["OmniGraph"]


def test_attach_runs_schema_preflight_before_graph_setup(
    attach, valid_arguments, graph_setup_recorder, monkeypatch
):
    import isaac_ros_io

    calls, core_result, sensor_specs = graph_setup_recorder

    def preflight():
        calls.append(("preflight",))

    monkeypatch.setattr(isaac_ros_io, "_require_omnigraph_schema", preflight, raising=False)

    assert attach(**valid_arguments) is None

    assert [kind for kind, *_ in calls] == ["preflight", "core", "sensors"]
    assert isaac_ros_io._core_io is core_result
    assert isaac_ros_io._sensor_specs is sensor_specs


def test_attach_rejects_missing_schema_without_graph_setup_or_runtime_enable(
    attach, valid_arguments, graph_setup_recorder, fake_usd_registry, monkeypatch
):
    import isaac_ros_io

    calls, _, _ = graph_setup_recorder
    previous_core_io = object()
    previous_sensor_specs = [object()]
    monkeypatch.setattr(isaac_ros_io, "_core_io", previous_core_io)
    monkeypatch.setattr(isaac_ros_io, "_sensor_specs", previous_sensor_specs)
    queries = fake_usd_registry(None)
    original_import = builtins.__import__

    def forbid_omni_import(name, globals=None, locals=None, fromlist=(), level=0):
        if name.split(".")[0] == "omni":
            pytest.fail(f"Unexpected runtime Omni import: {name}")
        return original_import(name, globals, locals, fromlist, level)

    with monkeypatch.context() as import_guard:
        import_guard.setattr(builtins, "__import__", forbid_omni_import)
        import_guard.setitem(sys.modules, "omni.kit.app", None)
        with pytest.raises(RuntimeError) as exc_info:
            attach(**valid_arguments)

    message = str(exc_info.value)
    assert "OmniGraph" in message
    assert "Kit boot" in message
    assert "plugin.toml" in message
    assert "kit_args" in message
    assert "--enable isaacsim.ros2.bridge --enable omni.graph" in message
    assert "--enable omni.usd.schema.omnigraph" in message
    assert "IsaacLab#9133" in message
    assert queries == ["OmniGraph"]
    assert calls == []
    assert isaac_ros_io._core_io is previous_core_io
    assert isaac_ros_io._sensor_specs is previous_sensor_specs


def test_attach_parses_sensors_then_sets_up_core_and_sensors(
    attach, valid_arguments, setup_recorder, monkeypatch
):
    import isaac_ros_io
    from isaac_ros_io import sensor_io

    calls, _, sensor_specs = setup_recorder
    config = valid_arguments["config"]
    config["sensors"] = {"namespace": "fleet/robot", "topics": {"imu": "/robot/imu"}}
    parse_sensor_config = sensor_io.parse_sensor_config

    def parse(config):
        calls.append(("parse", config))
        return parse_sensor_config(config)

    monkeypatch.setattr(sensor_io, "parse_sensor_config", parse)

    assert attach(**valid_arguments) is None

    assert [kind for kind, *_ in calls] == ["parse", "core", "sensors"]
    assert calls[0][1] is config
    _, core_stage, core_robot, core_config = calls[1]
    _, sensor_stage, sensor_robot, sensor_config, reserved_topics = calls[2]
    assert core_stage is sensor_stage is valid_arguments["stage"]
    assert core_robot == sensor_robot == valid_arguments["robot_prim"]
    assert core_config is config
    assert isinstance(sensor_config, sensor_io.SensorIoConfig)
    assert sensor_config.namespace == "fleet/robot"
    assert dict(sensor_config.topics) == {"imu": "/robot/imu"}
    assert reserved_topics == ("/clock", "/joint_states", "/joint_command")
    assert isaac_ros_io._sensor_specs is sensor_specs


@pytest.mark.parametrize(
    ("publish_clock", "expected_topics"),
    [
        (True, ("/sim_clock", "/joint_states", "/joint_command")),
        (False, ("/joint_states", "/joint_command")),
    ],
    ids=["clock_enabled", "clock_disabled"],
)
def test_attach_passes_configured_core_topics_to_sensor_setup(
    attach, valid_arguments, setup_recorder, publish_clock, expected_topics
):
    valid_arguments["config"]["core_io"] = {
        "clock_topic": "sim_clock",
        "publish_clock": publish_clock,
    }
    calls, _, _ = setup_recorder

    attach(**valid_arguments)

    assert [kind for kind, *_ in calls] == ["core", "sensors"]
    assert calls[1][4] == expected_topics


@pytest.mark.parametrize(
    ("value", "error", "error_name"),
    [({"unexpected": True}, ValueError, "unexpected"), ([], TypeError, "sensors")],
)
def test_attach_rejects_invalid_sensors_before_setup(
    attach, valid_arguments, setup_recorder, value, error, error_name
):
    valid_arguments["config"]["sensors"] = value
    calls, _, _ = setup_recorder

    with pytest.raises(error, match=re.escape(error_name)):
        attach(**valid_arguments)

    assert calls == []


def test_attach_passes_disabled_sensor_config_to_setup(attach, valid_arguments, setup_recorder):
    valid_arguments["config"]["sensors"] = {"enabled": False}
    calls, _, _ = setup_recorder

    attach(**valid_arguments)

    assert [kind for kind, *_ in calls] == ["core", "sensors"]
    assert calls[1][3].enabled is False


def test_attach_skips_sensor_setup_if_core_setup_raises(
    attach, valid_arguments, setup_recorder, monkeypatch
):
    from isaac_ros_io import core_graph

    calls, _, _ = setup_recorder
    setup_core_io = core_graph.setup_core_io

    def fail_setup(stage, robot_prim, config):
        setup_core_io(stage, robot_prim, config)
        raise RuntimeError("Core setup failed")

    monkeypatch.setattr(core_graph, "setup_core_io", fail_setup)

    with pytest.raises(RuntimeError, match=re.escape("Core setup failed")):
        attach(**valid_arguments)

    assert [kind for kind, *_ in calls] == ["core"]


def test_import_does_not_load_host_or_runtime_modules():
    repo_root = Path(__file__).resolve().parents[3]
    script = """
import sys

import isaac_ros_io
import isaac_ros_io.core_graph
import isaac_ros_io.drive_mode
import isaac_ros_io.sensor_io

forbidden = {"omni", "pxr", "isaacsim", "rclpy", "isaac_devkit", "usdrt"}
loaded = {module for module in sys.modules if module.split(".")[0] in forbidden}
assert not loaded, f"Unexpected modules loaded: {sorted(loaded)}"
"""
    result = subprocess.run(
        [sys.executable, "-c", script],
        cwd=repo_root,
        env={**os.environ, "PYTHONPATH": "src"},
        capture_output=True,
        text=True,
    )

    assert result.returncode == 0, result.stderr
