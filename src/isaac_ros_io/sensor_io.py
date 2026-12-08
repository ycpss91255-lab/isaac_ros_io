"""Integrate sensor publishers with attach for issue #28.

Attach sets up sensors after core I/O. The optional config["sensors"] mapping
accepts enabled (True by default), namespace (empty by default), topics
(absolute ROS 2 topic overrides keyed by sensor name), graph_root (defaults
to /World/isaac_ros_io/sensors), and default_width (defaults to 1280 pixels
for RGB cameras). Sensor topics must not collide with core I/O topics.
An empty discovery is only logged at INFO.
"""

import logging
import re
from collections.abc import Iterable, Mapping
from dataclasses import dataclass, field, fields, replace
from types import MappingProxyType
from typing import Any

from isaac_ros_io import sensors

_LOGGER = logging.getLogger(__name__)
_IDENTIFIER = re.compile(r"[A-Za-z_][A-Za-z0-9_]*")
_ABSOLUTE_TOPIC = re.compile(r"(?:/[A-Za-z_][A-Za-z0-9_]*)+")


@dataclass(frozen=True)
class SensorIoConfig:
    """Settings for discovery and creation of sensor publishers."""

    enabled: bool = True
    namespace: str = ""
    topics: Mapping[str, str] = field(default_factory=dict)
    graph_root: str = "/World/isaac_ros_io/sensors"
    default_width: int = 1280

    def __post_init__(self) -> None:
        if not isinstance(self.enabled, bool):
            raise ValueError(f"Invalid sensors.enabled: {self.enabled!r}")
        if not isinstance(self.namespace, str) or any(
            part and not _IDENTIFIER.fullmatch(part) for part in self.namespace.split("/")
        ):
            raise ValueError(f"Invalid sensors.namespace: {self.namespace!r}")
        if not (
            isinstance(self.graph_root, str)
            and self.graph_root.startswith("/")
            and all(part.isidentifier() for part in self.graph_root[1:].split("/"))
        ):
            raise ValueError(f"sensors.graph_root must be an absolute prim path: {self.graph_root!r}")
        if (
            isinstance(self.default_width, bool)
            or not isinstance(self.default_width, int)
            or self.default_width < 1
        ):
            raise ValueError(f"Invalid sensors.default_width: {self.default_width!r}")
        if not isinstance(self.topics, Mapping):
            raise TypeError("sensors.topics must be a mapping")

        topics = dict(self.topics)
        for name, topic in topics.items():
            if not isinstance(name, str) or not _IDENTIFIER.fullmatch(name):
                raise ValueError(f"Invalid sensor name in sensors.topics: {name!r}")
            if not isinstance(topic, str) or not _ABSOLUTE_TOPIC.fullmatch(topic):
                raise ValueError(f"Invalid absolute topic for sensor {name!r}: {topic!r}")
        object.__setattr__(self, "topics", MappingProxyType(topics))


def parse_sensor_config(config: Mapping[str, Any]) -> SensorIoConfig:
    """Validate and resolve the optional sensors section."""
    overrides = config.get("sensors")
    if overrides is None:
        return SensorIoConfig()
    if not isinstance(overrides, Mapping):
        raise TypeError("sensors must be a mapping")

    allowed = {option.name for option in fields(SensorIoConfig)}
    for key in overrides:
        if key not in allowed:
            raise ValueError(f"Unknown sensors key: {key!r}")
    return SensorIoConfig(**overrides)


def apply_topic_overrides(
    specs: Iterable[sensors.PublishSpec],
    topics: Mapping[str, str],
    reserved_topics: Iterable[str] = (),
) -> list[sensors.PublishSpec]:
    """Apply absolute topics and reject collisions across all publishers."""
    specs = list(specs)
    names = {spec.name for spec in specs}
    for name in topics:
        if name not in names:
            raise ValueError(f"Topic override for unknown sensor {name!r}")

    result = []
    reserved = set(reserved_topics)
    published_topics: dict[str, str] = {}
    for spec in specs:
        if spec.name in topics:
            topic = topics[spec.name]
            info_topic = spec.info_topic
            if info_topic is not None:
                info_topic = f"{topic.rsplit('/', 1)[0]}/camera_info"
            spec = replace(spec, topic=topic, info_topic=info_topic)
        for topic in (spec.topic, spec.info_topic):
            if topic is None:
                continue
            if topic in reserved:
                raise ValueError(
                    f"Sensor {spec.prim_path} topic {topic} collides with a core I/O topic"
                )
            if topic in published_topics:
                raise ValueError(
                    f"Duplicate topic {topic} for {published_topics[topic]} and {spec.prim_path}"
                )
            published_topics[topic] = spec.prim_path
        result.append(spec)
    return result


def setup_sensor_io(
    stage: Any,
    robot_prim: str,
    config: SensorIoConfig,
    *,
    og: Any = None,
    logger: logging.Logger | None = None,
    reserved_topics: Iterable[str] = (),
) -> list[sensors.PublishSpec]:
    """Discover sensors and apply their publisher specs to OmniGraph."""
    if logger is None:
        logger = _LOGGER
    if not config.enabled:
        logger.info("Sensor I/O disabled for %s", robot_prim)
        return []

    found = sensors.discover_sensors(stage, robot_prim, default_width=config.default_width)
    if not found:
        logger.info("No sensors found under %s", robot_prim)
        return []

    specs = sensors.build_specs(found, namespace=config.namespace)
    specs = apply_topic_overrides(specs, config.topics, reserved_topics=reserved_topics)
    if og is None:
        import omni.graph.core as og

    sensors.apply_specs(specs, og, graph_root=config.graph_root)
    topics = [
        topic for spec in specs for topic in (spec.topic, spec.info_topic) if topic is not None
    ]
    logger.info(
        "Configured %d sensor specs under %s with topics %s",
        len(specs),
        robot_prim,
        ", ".join(topics),
    )
    return specs
