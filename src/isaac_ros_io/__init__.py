"""ROS I/O plugin entry point for the Isaac host."""

import logging
from collections.abc import Mapping
from typing import Any

__all__ = ["attach"]

_LOGGER = logging.getLogger(__name__)
_core_io = None


def attach(stage: Any, robot_prim: str, config: Mapping[str, Any]) -> None:
    """Validate the plugin arguments and set up core ROS I/O.

    The isaac host calls this once before play via
    `ISAAC_IO_PLUGIN=isaac_ros_io:attach`. The host passes config as an
    mapping containing usd_path (an absolute path) and robot_prim
    (a prim path). The optional config["core_io"] mapping overrides
    the core graph settings.
    """
    if stage is None:
        raise ValueError("isaac_ros_io.attach: stage must not be None")
    if not isinstance(robot_prim, str):
        raise TypeError("isaac_ros_io.attach: robot_prim must be a string")
    if not robot_prim:
        raise ValueError("isaac_ros_io.attach: robot_prim must not be empty")
    if not isinstance(config, Mapping):
        raise TypeError("isaac_ros_io.attach: config must be a mapping")
    for key in ("usd_path", "robot_prim"):
        if key not in config:
            raise ValueError(f"isaac_ros_io.attach: config is missing {key!r}")

    _LOGGER.info(
        "isaac_ros_io.attach: robot_prim=%s usd_path=%s",
        robot_prim,
        config["usd_path"],
    )

    from isaac_ros_io import core_graph

    global _core_io
    _core_io = core_graph.setup_core_io(stage, robot_prim, config)
