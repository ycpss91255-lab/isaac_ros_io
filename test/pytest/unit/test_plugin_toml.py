import importlib
import tomllib
from pathlib import Path

import pytest


@pytest.fixture
def plugin():
    repo_root = Path(__file__).resolve().parents[3]
    with (repo_root / "plugin.toml").open("rb") as manifest:
        return tomllib.load(manifest)


def test_entry_point_resolves_to_callable(plugin):
    entry = plugin["entry"]
    assert entry == "isaac_ros_io:attach"

    module_name, attribute_name = entry.split(":")
    module = importlib.import_module(module_name)
    assert callable(getattr(module, attribute_name))


def test_kit_args_enable_required_extensions(plugin):
    args = plugin["kit_args"].split()
    adjacent_pairs = list(zip(args, args[1:]))

    assert ("--enable", "isaacsim.ros2.bridge") in adjacent_pairs
    assert ("--enable", "omni.graph") in adjacent_pairs
