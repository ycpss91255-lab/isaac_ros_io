"""Integrate sensor publishers with attach for issue #28.

Attach sets up sensors after core I/O. The optional config["sensors"] mapping
accepts enabled (True by default), namespace (empty by default), topics
(absolute ROS 2 topic overrides keyed by sensor name), graph_root (defaults
to /World/isaac_ros_io/sensors), and default_width (defaults to 1280 pixels
for RGB cameras). Sensor topics must not collide with core I/O topics.
The optional rates mapping sets camera and IMU publish rates in Hz. Keys
equal to SensorKind values are reserved for kind overrides. The camera,
depth_camera, and imu keys apply only to sensors of their respective kinds.
The lidar_2d and lidar_3d keys are rejected. All other keys target discovered
sensors by name and are rejected if the name is unknown or names a LiDAR.
A name override takes precedence over a kind override. A sensor named imu,
for example, can receive a rate only through the key for its own kind.
Optional render_hz and physics_hz override live rates used for planning.
When sensor I/O is enabled and rates is empty, setup warns before discovery
if either override is set.
The default physics provider reads the first physics scene without authoring
USD. The active engine determines which authored rate to use, with scene
metadata and authored Newton rates used to infer an unknown engine.
Missing rates default to 1000 Hz for Newton and 60 Hz for PhysX or an unknown
engine, with a warning recommending sensors.physics_hz. If the query fails,
planning logs a warning and uses 60 Hz.
RTX LiDAR owns its publish rate. The USD scanRateBaseHz is informational.
An empty discovery with valid rate keys is logged at INFO.
"""

import logging
import math
import re
from collections.abc import Callable, Iterable, Mapping
from dataclasses import dataclass, field, fields, replace
from types import MappingProxyType
from typing import Any

from isaac_ros_io import core_graph, sensors

_LOGGER = logging.getLogger(__name__)
_IDENTIFIER = re.compile(r"[A-Za-z_][A-Za-z0-9_]*")
_ABSOLUTE_TOPIC = re.compile(r"(?:/[A-Za-z_][A-Za-z0-9_]*)+")
_LIDAR_KINDS = (sensors.SensorKind.LIDAR_2D, sensors.SensorKind.LIDAR_3D)
_KIND_RATE_KEYS = frozenset(kind.value for kind in sensors.SensorKind)


def _validate_hz(value: Any, label: str) -> None:
    if (
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or value <= 0
        or not math.isfinite(value)
    ):
        raise ValueError(f"{label} must be a positive finite number: {value!r}")


@dataclass(frozen=True)
class SensorIoConfig:
    """Settings for discovery and creation of sensor publishers."""

    enabled: bool = True
    namespace: str = ""
    topics: Mapping[str, str] = field(default_factory=dict)
    graph_root: str = "/World/isaac_ros_io/sensors"
    default_width: int = 1280
    rates: Mapping[str, float] = field(default_factory=dict)
    render_hz: float | None = None
    physics_hz: float | None = None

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

        if not isinstance(self.rates, Mapping):
            raise TypeError("sensors.rates must be a mapping")
        rates = dict(self.rates)
        for name, rate in rates.items():
            if not isinstance(name, str) or not _IDENTIFIER.fullmatch(name):
                raise ValueError(f"Invalid sensor name in sensors.rates: {name!r}")
            if name in _LIDAR_KINDS:
                raise ValueError(f"The RTX LiDAR owns its publish rate: {name!r}")
            _validate_hz(rate, f"sensors.rates[{name!r}]")
        object.__setattr__(self, "rates", MappingProxyType(rates))
        for name in ("render_hz", "physics_hz"):
            rate = getattr(self, name)
            if rate is not None:
                _validate_hz(rate, f"sensors.{name}")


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


def _live_render_hz() -> float:
    from isaacsim.core.rendering_manager import RenderingManager

    return 1 / RenderingManager.get_dt()


def stage_physics_hz(
    stage: Any, engine: str | None = None, logger: logging.Logger | None = None
) -> float:
    """Read the first physics scene's rate in Hz without editing USD.

    Newton prefers its authored rate and falls back to an authored PhysX rate.
    PhysX uses its own authored rate. For an unknown engine, an applied PhysX
    API takes precedence over an applied Newton API or an authored Newton rate.
    Warn when using the engine default and raise ValueError for an invalid
    selected authored rate.
    """
    from pxr import UsdPhysics

    if engine not in ("newton", "physx"):
        engine = "unknown"
    scene = next((prim for prim in stage.Traverse() if prim.IsA(UsdPhysics.Scene)), None)
    if scene is not None:
        newton_attr = scene.GetAttribute("newton:timeStepsPerSecond")
        newton_authored = bool(newton_attr and newton_attr.HasAuthoredValue())
        if engine == "unknown":
            if sensors._has_authored_api(scene, "PhysxSceneAPI"):
                engine = "physx"
            elif newton_authored or sensors._has_authored_api(scene, "NewtonSceneAPI"):
                engine = "newton"

        if engine == "newton" and newton_authored:
            rate = newton_attr.Get()
            _validate_hz(rate, f"Physics rate for {scene.GetPath()}")
            return float(rate)
        if engine in ("newton", "physx"):
            physx_attr = scene.GetAttribute("physxScene:timeStepsPerSecond")
            if physx_attr and physx_attr.HasAuthoredValue():
                rate = physx_attr.Get()
                _validate_hz(rate, f"Physics rate for {scene.GetPath()}")
                return float(rate)

    default_hz = 1000.0 if engine == "newton" else 60.0
    if logger is None:
        logger = _LOGGER
    logger.warning(
        "Assuming %g Hz for physics engine %s. Set sensors.physics_hz explicitly.",
        default_hz,
        engine,
    )
    return default_hz


def _query_physics_engine(provider: Callable[[], str | None] | None) -> str | None:
    get_engine = core_graph._active_physics_engine if provider is None else provider
    try:
        return get_engine()
    except Exception:
        return None


def _resolve_source_hz(
    configured: float | None, provider: Callable[[], float], source: str, logger: logging.Logger
) -> float:
    if configured is not None:
        return configured
    try:
        rate = provider()
        _validate_hz(rate, source)
    except Exception as exc:
        logger.warning("Could not query %s rate, falling back to 60.0 Hz (%s)", source, exc)
        return 60.0
    return rate


def setup_sensor_io(
    stage: Any,
    robot_prim: str,
    config: SensorIoConfig,
    *,
    og: Any = None,
    logger: logging.Logger | None = None,
    reserved_topics: Iterable[str] = (),
    render_hz: Callable[[], float] | None = None,
    physics_hz: Callable[[], float] | None = None,
    physics_engine: Callable[[], str | None] | None = None,
) -> list[sensors.PublishSpec]:
    """Discover sensors and apply their publisher specs to OmniGraph.

    Enabled setup warns before discovery about source rate overrides set
    without publish rates. When planning publish rates, the default physics
    provider reads the stage using the active engine. A failed engine query
    leaves the engine unknown for scene-based inference.
    """
    if logger is None:
        logger = _LOGGER
    if not config.enabled:
        logger.info("Sensor I/O disabled for %s", robot_prim)
        return []

    if not config.rates:
        override_keys = [
            f"sensors.{key}"
            for key in ("render_hz", "physics_hz")
            if getattr(config, key) is not None
        ]
        if override_keys:
            logger.warning(
                "%s %s no effect without sensors.rates",
                ", ".join(override_keys),
                "has" if len(override_keys) == 1 else "have",
            )

    found = sensors.discover_sensors(stage, robot_prim, default_width=config.default_width)
    name_rates = {key: rate for key, rate in config.rates.items() if key not in _KIND_RATE_KEYS}
    if name_rates:
        sensor_names = {sensor.name for sensor in found}
        for key in name_rates:
            if key not in sensor_names:
                raise ValueError(f"Rate override for unknown sensor {key!r}")
        for sensor in found:
            if sensor.name in name_rates and sensor.kind in _LIDAR_KINDS:
                raise ValueError(f"The RTX LiDAR owns its publish rate: {sensor.name!r}")
    if not found:
        logger.info("No sensors found under %s", robot_prim)
        return []

    specs = sensors.build_specs(found, namespace=config.namespace)
    specs = apply_topic_overrides(specs, config.topics, reserved_topics=reserved_topics)
    if config.rates:
        render = _resolve_source_hz(
            config.render_hz, _live_render_hz if render_hz is None else render_hz, "render", logger
        )
        engine = None
        if config.physics_hz is None and physics_hz is None:
            engine = _query_physics_engine(physics_engine)
        physics = _resolve_source_hz(
            config.physics_hz,
            (lambda: stage_physics_hz(stage, engine, logger)) if physics_hz is None else physics_hz,
            "physics",
            logger,
        )
        for index, spec in enumerate(specs):
            rate = name_rates.get(spec.name, config.rates.get(spec.kind))
            if rate is None:
                continue
            plan = sensors.plan_rate(spec.kind, rate, render_hz=render, physics_hz=physics)
            specs[index] = replace(spec, trigger=plan.trigger, step=plan.step, publish_hz=rate)
            if plan.warning:
                logger.warning("Sensor %s: %s", spec.prim_path, plan.warning)
            logger.info(
                "Sensor %s publish rate: requested %g Hz, estimated %g Hz (%s, step %d)",
                spec.prim_path, rate, plan.achieved_hz, plan.trigger, plan.step,
            )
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
