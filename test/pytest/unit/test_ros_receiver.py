import importlib.util
import json
import subprocess
import sys
from pathlib import Path

import pytest


RECEIVER_PATH = (
    Path(__file__).resolve().parents[3] / "test" / "integration" / "ros_receiver.py"
)
MODULE_NAME = "_ros_receiver_under_test"


@pytest.fixture(scope="module")
def receiver():
    spec = importlib.util.spec_from_file_location(MODULE_NAME, RECEIVER_PATH)
    module = importlib.util.module_from_spec(spec)
    with pytest.MonkeyPatch.context() as patch:
        patch.setitem(sys.modules, MODULE_NAME, module)
        spec.loader.exec_module(module)
        yield module


def test_stamp_to_sec(receiver):
    assert receiver.stamp_to_sec(12, 345_000_000) == pytest.approx(12.345)


@pytest.mark.parametrize("times", [[], [1.0], [1.0, 1.0]])
def test_rate_hz_without_positive_span(receiver, times):
    assert receiver.rate_hz(times) is None


def test_rate_hz(receiver):
    times = [2.0 + index / 10 for index in range(11)]

    assert receiver.rate_hz(times) == pytest.approx(10.0)


def test_topic_stats_empty(receiver):
    assert receiver.TopicStats("/clock").to_dict() == {
        "topic": "/clock",
        "count": 0,
        "stamp_rate_hz": None,
        "wall_rate_hz": None,
        "first_stamp": None,
        "last_stamp": None,
        "non_monotonic": 0,
        "names": [],
    }


def test_topic_stats_without_stamps(receiver):
    stats = receiver.TopicStats("/camera")
    stats.add(None, 10.0)
    stats.add(None, 10.5)

    assert stats.to_dict() == {
        "topic": "/camera",
        "count": 2,
        "stamp_rate_hz": None,
        "wall_rate_hz": pytest.approx(2.0),
        "first_stamp": None,
        "last_stamp": None,
        "non_monotonic": 0,
        "names": [],
    }


def test_topic_stats_joint_names_and_non_monotonic_stamps(receiver):
    stats = receiver.TopicStats("/joint_states")
    stats.add(2.0, 10.0, names=["wrist", "elbow"])
    stats.add(None, 10.5, names=["shoulder", "elbow"])
    stats.add(1.0, 11.0, names=["wrist"])
    stats.add(1.0, 11.5)
    stats.add(5.0, 12.0)
    stats.add(4.0, 12.5)

    assert stats.to_dict() == {
        "topic": "/joint_states",
        "count": 6,
        "stamp_rate_hz": pytest.approx(2.0),
        "wall_rate_hz": pytest.approx(2.0),
        "first_stamp": 2.0,
        "last_stamp": 4.0,
        "non_monotonic": 2,
        "names": ["elbow", "shoulder", "wrist"],
    }


def test_parse_args_defaults(receiver):
    args = receiver.parse_args([])

    assert args.seconds == 10.0
    assert args.clock_topic == "/clock"
    assert args.joint_states_topic == "/joint_states"
    assert args.camera_topic is None
    assert args.strict is False


def test_parse_args_overrides(receiver):
    args = receiver.parse_args(
        [
            "--seconds", "2.5",
            "--clock-topic", "/sim/clock",
            "--joint-states-topic", "/robot/joints",
            "--camera-topic", "/camera/image",
            "--strict",
        ]
    )

    assert args.seconds == 2.5
    assert args.clock_topic == "/sim/clock"
    assert args.joint_states_topic == "/robot/joints"
    assert args.camera_topic == "/camera/image"
    assert args.strict is True


def test_parse_args_rejects_zero_seconds(receiver):
    with pytest.raises(SystemExit) as exc:
        receiver.parse_args(["--seconds", "0"])

    assert exc.value.code == 2


def test_build_report(receiver):
    clock = receiver.TopicStats("/clock")
    clock.add(3.0, 10.0)
    clock.add(4.0, 10.5)
    joints = receiver.TopicStats("/joint_states")
    joints.add(3.0, 10.0, names=["elbow"])

    report = receiver.build_report([clock, joints], 2.5)

    assert report == {
        "duration_sec": 2.5,
        "topics": {"/clock": clock.to_dict(), "/joint_states": joints.to_dict()},
    }
    assert json.loads(json.dumps(report)) == report


@pytest.mark.parametrize(
    ("strict", "joint_count", "expected"),
    [(False, 0, 0), (False, 1, 0), (True, 0, 1), (True, 1, 0)],
)
def test_exit_code(receiver, strict, joint_count, expected):
    clock = receiver.TopicStats("/clock")
    clock.add(3.0, 10.0)
    joints = receiver.TopicStats("/joint_states")
    if joint_count:
        joints.add(3.0, 10.0)
    report = receiver.build_report([clock, joints], 1.0)

    assert receiver.exit_code(report, strict) == expected


def test_import_does_not_load_ros_modules():
    script = """
import importlib.util
import sys

name, path = sys.argv[1:]
spec = importlib.util.spec_from_file_location(name, path)
module = importlib.util.module_from_spec(spec)
sys.modules[name] = module
spec.loader.exec_module(module)

forbidden = {"rclpy", "rosgraph_msgs", "sensor_msgs"}
loaded = {module for module in sys.modules if module.split(".")[0] in forbidden}
assert not loaded, f"Unexpected modules loaded: {sorted(loaded)}"
"""
    result = subprocess.run(
        [sys.executable, "-c", script, MODULE_NAME, str(RECEIVER_PATH)],
        capture_output=True,
        text=True,
    )

    assert result.returncode == 0, result.stderr
