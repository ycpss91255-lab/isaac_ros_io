"""ROS I/O plugin entry point for the Isaac host."""

import logging
from collections.abc import Mapping
from typing import Any

__all__ = ["attach"]

_LOGGER = logging.getLogger(__name__)
_core_io = None
_sensor_specs = None


def _require_omnigraph_schema(schema_registry=None) -> None:
    """Check that Kit registered the OmniGraph USD schema at boot."""
    if schema_registry is None:
        from pxr import Usd

        schema_registry = Usd.SchemaRegistry()
    if schema_registry.FindConcretePrimDefinition("OmniGraph") is None:
        raise RuntimeError(
            "The OmniGraph extensions must be enabled at Kit boot. "
            "Pass plugin.toml kit_args (--enable isaacsim.ros2.bridge --enable omni.graph) "
            "or enable the schema at boot with --enable omni.usd.schema.omnigraph. "
            "See IsaacLab#9133."
        )


def attach(stage: Any, robot_prim: str, config: Mapping[str, Any]) -> None:
    """Validate the plugin arguments and set up core and sensor ROS I/O.

    The isaac host calls this once before play via
    `ISAAC_IO_PLUGIN=isaac_ros_io:attach`. The host passes config as an
    mapping containing usd_path (an absolute path) and robot_prim
    (a prim path). The optional config["core_io"] mapping overrides
    the core graph settings. The optional config["sensors"] mapping controls
    the sensor publishers set up after the core graph.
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

    _require_omnigraph_schema()

    _LOGGER.info(
        "isaac_ros_io.attach: robot_prim=%s usd_path=%s",
        robot_prim,
        config["usd_path"],
    )

    from isaac_ros_io import core_graph, sensor_io

    global _core_io, _sensor_specs
    sensor_cfg = sensor_io.parse_sensor_config(config)
    core_cfg = core_graph.parse_core_config(config)
    _core_io = core_graph.setup_core_io(stage, robot_prim, config)
    _sensor_specs = sensor_io.setup_sensor_io(
        stage, robot_prim, sensor_cfg, reserved_topics=core_graph.core_topics(core_cfg)
    )
