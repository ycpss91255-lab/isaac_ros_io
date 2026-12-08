import inspect
import logging
import os
import re
import subprocess
import sys
from pathlib import Path
from types import MappingProxyType

import pytest


@pytest.fixture
def attach():
    from isaac_ros_io import attach

    return attach


@pytest.fixture
def setup_recorder(monkeypatch):
    import isaac_ros_io
    import isaac_ros_io.core_graph

    calls = []
    result = object()

    def setup(stage, robot_prim, config):
        calls.append((stage, robot_prim, config))
        return result

    monkeypatch.setattr(isaac_ros_io, "_core_io", None, raising=False)
    monkeypatch.setattr(isaac_ros_io.core_graph, "setup_core_io", setup)
    return calls, result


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

    calls, result = setup_recorder

    assert attach(**valid_arguments) is None

    assert len(calls) == 1
    stage, robot_prim, config = calls[0]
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
    attach, valid_arguments, argument, value, error, error_name, setup_recorder
):
    valid_arguments[argument] = value
    message_pattern = rf"(?s)\A(?=.*isaac_ros_io\.attach)(?=.*\b{re.escape(error_name)}\b)"

    with pytest.raises(error, match=message_pattern):
        attach(**valid_arguments)

    calls, _ = setup_recorder
    assert calls == []


def test_import_does_not_load_host_or_runtime_modules():
    repo_root = Path(__file__).resolve().parents[3]
    script = """
import sys

import isaac_ros_io
import isaac_ros_io.core_graph
import isaac_ros_io.drive_mode

forbidden = {"omni", "pxr", "rclpy", "isaac_devkit", "isaacsim", "usdrt"}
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
