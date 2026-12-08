import importlib.util
import json
import subprocess
import sys
from pathlib import Path

import pytest


REPO_ROOT = Path(__file__).resolve().parents[3]
RUNNER_PATH = REPO_ROOT / "test" / "integration" / "runner.py"
MODULE_NAME = "_integration_runner_under_test"


@pytest.fixture(scope="module")
def runner():
    spec = importlib.util.spec_from_file_location(MODULE_NAME, RUNNER_PATH)
    module = importlib.util.module_from_spec(spec)
    with pytest.MonkeyPatch.context() as patch:
        patch.setitem(sys.modules, MODULE_NAME, module)
        spec.loader.exec_module(module)
        yield module


@pytest.fixture
def usd_file(tmp_path):
    path = tmp_path / "robot.usd"
    path.touch()
    return path


def test_parse_args_defaults(runner, usd_file):
    args = runner.parse_args(["--usd", str(usd_file), "--robot-prim", "/Robot"])

    assert args.usd == str(usd_file)
    assert args.robot_prim == "/Robot"
    assert args.engine == "physx"
    assert args.seconds == 10.0
    assert args.headless is True
    assert args.plugin_toml == runner.DEFAULT_PLUGIN_TOML == REPO_ROOT / "plugin.toml"
    assert args.kit_arg == []
    assert args.timeout is None


def test_parse_args_overrides(runner, usd_file, tmp_path):
    plugin_toml = tmp_path / "custom.toml"
    plugin_toml.touch()
    args = runner.parse_args(
        [
            "--usd", str(usd_file),
            "--robot-prim", "/World/Robot",
            "--engine", "newton",
            "--seconds", "2.5",
            "--no-headless",
            "--plugin-toml", str(plugin_toml),
            "--kit-arg=--/log/level=info",
            "--kit-arg=--/app/fastShutdown=true",
            "--timeout", "15.5",
        ]
    )

    assert args.usd == str(usd_file)
    assert args.robot_prim == "/World/Robot"
    assert args.engine == "newton"
    assert args.seconds == 2.5
    assert args.headless is False
    assert args.plugin_toml == plugin_toml
    assert args.kit_arg == ["--/log/level=info", "--/app/fastShutdown=true"]
    assert args.timeout == 15.5


def test_parse_args_accepts_usd_url(runner):
    url = "omniverse://host/a.usd"

    assert runner.parse_args(["--usd", url, "--robot-prim", "/Robot"]).usd == url


@pytest.mark.parametrize(
    ("option", "value"),
    [
        ("--usd", None),
        ("--robot-prim", None),
        ("--usd", "missing.usd"),
        ("--robot-prim", "robot"),
        ("--robot-prim", "/"),
        ("--engine", "bullet"),
        ("--seconds", "0"),
        ("--seconds", "-1"),
        ("--seconds", "nan"),
        ("--seconds", "inf"),
        ("--timeout", "0"),
    ],
)
def test_parse_args_errors(runner, usd_file, monkeypatch, option, value):
    monkeypatch.chdir(usd_file.parent)
    options = {"--usd": str(usd_file), "--robot-prim": "/Robot"}
    if value is None:
        del options[option]
    else:
        options[option] = value
    argv = [item for pair in options.items() for item in pair]

    with pytest.raises(SystemExit) as exc:
        runner.parse_args(argv)

    assert exc.value.code == 2


def test_load_repo_plugin_kit_args(runner):
    args = runner.load_plugin_kit_args(REPO_ROOT / "plugin.toml")
    pairs = list(zip(args, args[1:]))

    assert ("--enable", "isaacsim.ros2.bridge") in pairs
    assert ("--enable", "omni.graph") in pairs


def test_load_plugin_kit_args_missing_key(runner, tmp_path):
    path = tmp_path / "plugin.toml"
    path.write_text('entry = "example:attach"\n', encoding="utf-8")

    assert runner.load_plugin_kit_args(path) == []


def test_load_plugin_kit_args_rejects_non_string(runner, tmp_path):
    path = tmp_path / "plugin.toml"
    path.write_text('kit_args = ["--enable", "omni.graph"]\n', encoding="utf-8")

    with pytest.raises(ValueError, match="kit_args"):
        runner.load_plugin_kit_args(path)


def test_runner_constants(runner):
    assert runner.ENGINES == ("physx", "newton")
    assert runner.REPO_ROOT == REPO_ROOT
    assert runner.EXIT_OK == 0
    assert runner.EXIT_FAILURE == 1


@pytest.mark.parametrize(
    ("engine", "expected"),
    [
        ("physx", ["--/exts/isaacsim.core.simulation_manager/default_engine=physx"]),
        (
            "newton",
            [
                "--/exts/isaacsim.core.simulation_manager/default_engine=newton",
                "--enable",
                "isaacsim.physics.newton",
            ],
        ),
    ],
)
def test_engine_kit_args(runner, engine, expected):
    assert runner.engine_kit_args(engine) == expected


def test_engine_kit_args_rejects_unknown_engine(runner):
    with pytest.raises(ValueError, match="bullet"):
        runner.engine_kit_args("bullet")


def test_build_kit_args_preserves_order_and_inputs(runner):
    plugin = ["--enable", "omni.graph"]
    extra = ["--/log/level=info"]

    args = runner.build_kit_args("newton", plugin, extra)

    assert args == [
        *runner.engine_kit_args("newton"),
        "--enable",
        "omni.graph",
        "--/log/level=info",
    ]
    assert args is not plugin
    assert args is not extra
    assert plugin == ["--enable", "omni.graph"]
    assert extra == ["--/log/level=info"]
    assert runner.build_kit_args("physx", plugin) == [
        *runner.engine_kit_args("physx"),
        *plugin,
    ]


@pytest.mark.parametrize("headless", [True, False])
def test_simulation_app_config_copies_kit_args(runner, headless):
    kit_args = ["--/log/level=info"]
    config = runner.simulation_app_config(headless, kit_args)
    kit_args.append("--/app/fastShutdown=true")

    assert config == {"headless": headless, "extra_args": ["--/log/level=info"]}


def test_play_settings_default(runner):
    assert runner.PLAY_RATE_HZ == 60
    assert runner.play_settings() == {
        "/app/runLoops/main/rateLimitEnabled": True,
        "/app/runLoops/main/rateLimitFrequency": 60,
        "/app/player/useFixedTimeStepping": True,
    }


def test_play_settings_custom_rate(runner):
    assert runner.play_settings(30)["/app/runLoops/main/rateLimitFrequency"] == 30


@pytest.mark.parametrize("rate_hz", [0, -1, 1.5, True, "60"])
def test_play_settings_rejects_invalid_rate(runner, rate_hz):
    with pytest.raises(ValueError, match="rate_hz"):
        runner.play_settings(rate_hz)


def test_apply_play_settings_sets_each_value_in_order(runner):
    class RecordingSettings:
        def __init__(self):
            self.calls = []

        def set(self, key, value):
            self.calls.append((key, value))

    settings = RecordingSettings()
    values = {
        "/app/runLoops/main/rateLimitFrequency": 30,
        "/app/runLoops/main/rateLimitEnabled": True,
        "/app/player/useFixedTimeStepping": True,
    }

    runner.apply_play_settings(settings, values)

    assert settings.calls == list(values.items())


def test_attach_config_resolves_relative_usd(runner, usd_file, monkeypatch):
    monkeypatch.chdir(usd_file.parent)

    assert runner.attach_config(usd_file.name, "/Robot") == {
        "usd_path": str(usd_file.resolve()),
        "robot_prim": "/Robot",
    }


def test_attach_config_preserves_usd_url(runner):
    url = "https://example.com/robot.usd"

    assert runner.attach_config(url, "/World/Robot") == {
        "usd_path": url,
        "robot_prim": "/World/Robot",
    }


@pytest.mark.parametrize(
    ("seconds", "timeout", "expected"),
    [(5, None, 60.0), (30, None, 120.0), (30, 12.5, 12.5)],
)
def test_wall_timeout(runner, seconds, timeout, expected):
    actual = (
        runner.wall_timeout(seconds)
        if timeout is None
        else runner.wall_timeout(seconds, timeout)
    )

    assert actual == expected


@pytest.mark.parametrize(
    ("sim_time", "wall_elapsed", "expected"),
    [
        (9.9, 59.9, "running"),
        (10.0, 59.9, "done"),
        (9.9, 60.0, "timeout"),
        (10.0, 61.0, "done"),
    ],
)
def test_loop_state(runner, sim_time, wall_elapsed, expected):
    assert runner.loop_state(sim_time, wall_elapsed, 10.0, 60.0) == expected


def test_format_status(runner):
    expected = {"status": "done", "sim_time": 10.0, "engine": "newton"}
    prefix = "isaac_ros_io runner: "
    line = runner.format_status("done", sim_time=10.0, engine="newton")

    assert line.startswith(prefix)
    assert line.splitlines() == [line]
    assert json.loads(line[len(prefix):]) == expected
    assert line == prefix + json.dumps(expected, sort_keys=True)


def test_import_does_not_load_host_or_runtime_modules():
    script = """
import importlib.util
import sys

name, path = sys.argv[1:]
spec = importlib.util.spec_from_file_location(name, path)
module = importlib.util.module_from_spec(spec)
sys.modules[name] = module
spec.loader.exec_module(module)

forbidden = {"omni", "pxr", "carb", "isaacsim", "rclpy", "usdrt"}
loaded = {module for module in sys.modules if module.split(".")[0] in forbidden}
assert not loaded, f"Unexpected modules loaded: {sorted(loaded)}"
"""
    result = subprocess.run(
        [sys.executable, "-c", script, MODULE_NAME, str(RUNNER_PATH)],
        capture_output=True,
        text=True,
    )

    assert result.returncode == 0, result.stderr
