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


def test_attach_returns_none_and_logs_at_info(attach, valid_arguments, caplog):
    with caplog.at_level(logging.INFO, logger="isaac_ros_io"):
        assert attach(**valid_arguments) is None

    assert any(
        record.name == "isaac_ros_io" and record.levelno == logging.INFO
        for record in caplog.records
    )


def test_attach_accepts_non_dict_mapping(attach, valid_arguments):
    valid_arguments["config"] = MappingProxyType(valid_arguments["config"])

    assert attach(**valid_arguments) is None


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
    attach, valid_arguments, argument, value, error, error_name
):
    valid_arguments[argument] = value
    message_pattern = rf"(?s)\A(?=.*isaac_ros_io\.attach)(?=.*\b{re.escape(error_name)}\b)"

    with pytest.raises(error, match=message_pattern):
        attach(**valid_arguments)


def test_import_does_not_load_host_or_runtime_modules():
    repo_root = Path(__file__).resolve().parents[3]
    script = """
import sys

import isaac_ros_io

forbidden = {"omni", "pxr", "rclpy", "isaac_devkit"}
loaded = forbidden.intersection(sys.modules)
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
