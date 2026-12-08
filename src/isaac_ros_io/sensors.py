"""Discover authored sensors and build ROS 2 publisher graphs.

Discovery mirrors asset_converter's USD authoring: Camera prims with a
matching depth RenderProduct outside /Render are depth cameras, OmniLidar
prims use the generic LiDAR core API and emitter elevations, and
IsaacImuSensor prims are IMUs. USD stores no RGB camera resolution, so the
caller supplies the width and the aperture ratio determines the height.
Camera and IMU publishers use every playback tick by default. For a requested
publish_hz, cameras choose the closest rate through frame skipping. IMUs
compare gated playback ticks and physics steps, preferring playback on ties.
LiDAR rate_hz records USD scanRateBaseHz for information only. The RTX LiDAR
owns its publish rate.

The camera helpers use frameSkipCount, deprecated in Isaac Sim 6.2. The
replacement omni:sensor:tickRate requires editing the USD prim and can still
allow the writer to republish stale frames at the original topic rate.

Every publisher uses RELIABLE QoS by default, which matches both reliable
and best-effort subscribers. Topics follow
`/<namespace>/<sensor>/{image_raw,camera_info,scan,points,data}`, and each
`frame_id` is the sensor prim name. `attach()` calls this module through
`isaac_ros_io.sensor_io` after setting up the core I/O graph (#28).

Node type IDs were checked against Isaac Sim 6.2.0.1. The caller injects og.
"""

import json
import math
import re
from collections.abc import Iterable
from dataclasses import dataclass
from enum import Enum
from typing import TYPE_CHECKING, Any

if TYPE_CHECKING:
    from pxr import Usd


TICK = "omni.graph.action.OnPlaybackTick"
PHYSICS_STEP = "isaacsim.core.nodes.OnPhysicsStep"
SIMULATION_GATE = "isaacsim.core.nodes.IsaacSimulationGate"
CONTEXT = "isaacsim.ros2.bridge.ROS2Context"
RENDER_PRODUCT = "isaacsim.core.nodes.IsaacCreateRenderProduct"
RUN_ONCE = "isaacsim.core.nodes.OgnIsaacRunOneSimulationFrame"
CAMERA_HELPER = "isaacsim.ros2.bridge.ROS2CameraHelper"
CAMERA_INFO_HELPER = "isaacsim.ros2.bridge.ROS2CameraInfoHelper"
LIDAR_HELPER = "isaacsim.ros2.bridge.ROS2RtxLidarHelper"
READ_SIM_TIME = "isaacsim.core.nodes.IsaacReadSimulationTime"
READ_IMU = "isaacsim.sensors.physics.IsaacReadIMU"
PUBLISH_IMU = "isaacsim.ros2.bridge.ROS2PublishImu"


class SensorKind(str, Enum):
    """Sensor kinds supported by the ROS 2 publishers."""

    CAMERA = "camera"
    DEPTH_CAMERA = "depth_camera"
    LIDAR_2D = "lidar_2d"
    LIDAR_3D = "lidar_3d"
    IMU = "imu"


@dataclass(frozen=True)
class QosProfile:
    """QoS settings shared by the ROS 2 bridge publishers."""

    reliability: str = "reliable"
    history: str = "keepLast"
    depth: int = 10
    durability: str = "volatile"

    def to_json(self) -> str:
        """Serialize the profile in the format consumed by the bridge."""
        return json.dumps(
            {
                "history": self.history,
                "depth": self.depth,
                "reliability": self.reliability,
                "durability": self.durability,
                "deadline": 0.0,
                "lifespan": 0.0,
                "liveliness": "systemDefault",
                "leaseDuration": 0.0,
            },
            sort_keys=True,
        )


RELIABLE_QOS = QosProfile()


@dataclass(frozen=True)
class SensorPrim:
    """Sensor metadata from USD, with informational LiDAR rate_hz."""

    path: str
    name: str
    kind: SensorKind
    width: int | None = None
    height: int | None = None
    render_product: str | None = None
    rate_hz: float | None = None


@dataclass(frozen=True)
class PublishSpec:
    """ROS 2 publication settings, with informational LiDAR rate_hz."""

    prim_path: str
    name: str
    kind: SensorKind
    topic: str
    frame_id: str
    msg_type: str
    qos: QosProfile
    rate_hz: float | None = None
    info_topic: str | None = None
    width: int | None = None
    height: int | None = None
    encoding: str | None = None
    render_product: str | None = None
    helper_type: str | None = None
    trigger: str = "playback_tick"
    step: int = 1
    publish_hz: float | None = None


@dataclass(frozen=True)
class RatePlan:
    """Trigger and tick interval for a requested publish rate."""

    trigger: str
    step: int
    achieved_hz: float | None
    warning: str | None


_CAMERAS = (SensorKind.CAMERA, SensorKind.DEPTH_CAMERA)
_LIDARS = (SensorKind.LIDAR_2D, SensorKind.LIDAR_3D)
_PUBLISH_SETTINGS = {
    SensorKind.CAMERA: ("image_raw", "Image", "rgb", "rgb8"),
    SensorKind.DEPTH_CAMERA: ("image_raw", "Image", "depth", "32FC1"),
    SensorKind.LIDAR_2D: ("scan", "LaserScan", "laser_scan", None),
    SensorKind.LIDAR_3D: ("points", "PointCloud2", "point_cloud", None),
    SensorKind.IMU: ("data", "Imu", None, None),
}
_GRAPH_ROOT = "/World/isaac_ros_io/sensors"


def _best_rate_step(source_hz: float, rate_hz: float) -> tuple[int, float, float]:
    """Return the step, achieved rate, and relative error for one source."""
    ratio = source_hz / rate_hz
    candidates = []
    for step in (max(1, math.floor(ratio)), max(1, math.ceil(ratio))):
        achieved_hz = source_hz / step
        error = abs(achieved_hz - rate_hz) / rate_hz
        candidates.append((step, achieved_hz, error))
    return min(candidates, key=lambda candidate: candidate[2])


def plan_rate(
    kind: SensorKind, rate_hz: float | None, *, render_hz: float, physics_hz: float
) -> RatePlan:
    """Minimize relative rate error, preferring smaller steps and playback on ties."""
    if rate_hz is None:
        return RatePlan("playback_tick", 1, None, None)
    kind = SensorKind(kind)
    if kind in _LIDARS:
        raise ValueError("The RTX LiDAR owns its publish rate")

    trigger = "playback_tick"
    source_hz = render_hz
    step, achieved_hz, error = _best_rate_step(source_hz, rate_hz)
    if kind == SensorKind.IMU:
        physics_step, physics_achieved_hz, physics_error = _best_rate_step(physics_hz, rate_hz)
        if physics_error < error and not math.isclose(physics_error, error):
            trigger = "physics_step"
            source_hz = physics_hz
            step, achieved_hz, error = physics_step, physics_achieved_hz, physics_error

    limit = None
    if source_hz < rate_hz:
        render_limits = render_hz < rate_hz
        physics_limits = kind == SensorKind.IMU and physics_hz < rate_hz
        if render_limits and physics_limits:
            limit = (
                f"render rate {render_hz:g} Hz and physics rate {physics_hz:g} Hz "
                "are both below the requested rate"
            )
        elif physics_limits:
            limit = f"physics rate {physics_hz:g} Hz is below the requested rate"
        else:
            limit = f"render rate {render_hz:g} Hz is below the requested rate"
        if physics_limits:
            limit += (
                ". Set sensors.physics_hz or the authored physics rate to at least "
                "the requested rate for the physics-step trigger"
            )

    warning = None
    if limit or error > 0.05:
        warning = f"{kind.value} requested {rate_hz:g} Hz, estimated {achieved_hz:g} Hz"
        if limit:
            warning += f" ({limit})"
    return RatePlan(trigger, step, achieved_hz, warning)


def _has_authored_api(prim: "Usd.Prim", schema: str) -> bool:
    schemas = prim.GetMetadata("apiSchemas")
    return schemas is not None and schema in schemas.GetAddedOrExplicitItems()


def discover_sensors(
    stage: "Usd.Stage", robot_prim: str, *, default_width: int = 1280
) -> list[SensorPrim]:
    """Find supported sensor prims in robot subtree traversal order."""
    from pxr import Sdf, Usd

    if isinstance(default_width, bool) or not isinstance(default_width, int) or default_width <= 0:
        raise ValueError("default_width must be a positive integer")

    robot = stage.GetPrimAtPath(robot_prim)
    if not robot:
        raise ValueError(f"Invalid robot prim: {robot_prim}")

    render_root = Sdf.Path("/Render")
    depth_products = {}
    for product in stage.Traverse():
        if (
            product.GetTypeName() == "RenderProduct"
            and not product.GetPath().HasPrefix(render_root)
            and _has_authored_api(product, "OmniSensorDepthSensorSingleViewAPI")
        ):
            rel = product.GetRelationship("camera")
            targets = rel.GetTargets() if rel else []
            if len(targets) == 1:
                depth_products.setdefault(targets[0], product)

    sensors = []
    for prim in Usd.PrimRange(robot):
        path = str(prim.GetPath())
        name = prim.GetName()
        type_name = prim.GetTypeName()
        if type_name == "Camera":
            product = depth_products.get(prim.GetPath())
            if product is not None:
                product_path = str(product.GetPath())
                attr = product.GetAttribute("resolution")
                resolution = attr.Get() if attr and attr.HasAuthoredValueOpinion() else None
                if resolution is None:
                    raise ValueError(f"RenderProduct {product_path} must have an authored resolution")
                width, height = int(resolution[0]), int(resolution[1])
                if width <= 0 or height <= 0:
                    raise ValueError(f"RenderProduct {product_path} must have positive dimensions")
                sensor = SensorPrim(
                    path, name, SensorKind.DEPTH_CAMERA, width, height, product_path
                )
            else:
                horizontal = prim.GetAttribute("horizontalAperture").Get()
                vertical = prim.GetAttribute("verticalAperture").Get()
                if not horizontal or horizontal < 0 or not vertical or vertical < 0:
                    raise ValueError(f"Camera {path} must have positive apertures")
                height = round(default_width * vertical / horizontal)
                sensor = SensorPrim(path, name, SensorKind.CAMERA, default_width, height)
        elif type_name == "OmniLidar":
            if not _has_authored_api(prim, "OmniSensorGenericLidarCoreAPI"):
                raise ValueError(f"LiDAR {path} is missing OmniSensorGenericLidarCoreAPI")
            elevations = prim.GetAttribute("omni:sensor:Core:emitterState:s001:elevationDeg").Get()
            if elevations is None or len(elevations) == 0:
                raise ValueError(f"LiDAR {path} must have emitter elevations")
            kind = SensorKind.LIDAR_2D if len(set(elevations)) == 1 else SensorKind.LIDAR_3D
            scan_rate = prim.GetAttribute("omni:sensor:Core:scanRateBaseHz")
            rate = scan_rate.Get() if scan_rate and scan_rate.HasAuthoredValueOpinion() else None
            sensor = SensorPrim(path, name, kind, rate_hz=float(rate) if rate is not None else None)
        elif type_name == "IsaacImuSensor":
            sensor = SensorPrim(path, name, SensorKind.IMU)
        else:
            continue
        sensors.append(sensor)
    return sensors


def topic_names(name: str, kind: SensorKind, namespace: str = "") -> tuple[str, str | None]:
    """Return the absolute sensor topic and optional camera info topic."""
    segments = tuple(filter(None, (*namespace.split("/"), name)))
    suffix = _PUBLISH_SETTINGS[kind][0]
    topic = "/" + "/".join((*segments, suffix))
    info_topic = "/" + "/".join((*segments, "camera_info")) if kind in _CAMERAS else None
    return topic, info_topic


def build_specs(
    sensors: Iterable[SensorPrim], *, namespace: str = "", qos: QosProfile = RELIABLE_QOS
) -> list[PublishSpec]:
    """Build publisher specs and reject conflicting topic or frame names."""
    specs = []
    topics: dict[str, str] = {}
    frames: dict[str, str] = {}
    for sensor in sensors:
        name = sensor.name
        if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", name):
            raise ValueError(f"Invalid sensor name {name!r} on {sensor.path}")

        topic, info_topic = topic_names(name, sensor.kind, namespace)
        for published_topic in (topic, info_topic):
            if published_topic is None:
                continue
            if published_topic in topics:
                raise ValueError(
                    f"Duplicate topic {published_topic} for {topics[published_topic]} and {sensor.path}"
                )
            topics[published_topic] = sensor.path
        if name in frames:
            raise ValueError(f"Duplicate frame ID {name} for {frames[name]} and {sensor.path}")
        frames[name] = sensor.path

        _, message, helper_type, encoding = _PUBLISH_SETTINGS[sensor.kind]
        specs.append(
            PublishSpec(
                prim_path=sensor.path,
                name=name,
                kind=sensor.kind,
                topic=topic,
                frame_id=name,
                msg_type=f"sensor_msgs/msg/{message}",
                qos=qos,
                rate_hz=sensor.rate_hz,
                info_topic=info_topic,
                width=sensor.width,
                height=sensor.height,
                encoding=encoding,
                render_product=sensor.render_product,
                helper_type=helper_type,
            )
        )
    return specs


def graph_edits(
    spec: PublishSpec,
) -> tuple[list[tuple[str, str]], list[tuple[str, object]], list[tuple[str, str]]]:
    """Return node creation, attribute values, and connections for a spec."""
    nodes = [("OnPlaybackTick", TICK), ("Context", CONTEXT)]
    values: list[tuple[str, object]] = []
    connects: list[tuple[str, str]] = []
    publishers: list[tuple[str, str | None]]
    tick = "OnPlaybackTick.outputs:tick"

    if spec.kind in _CAMERAS:
        nodes.extend([
            ("RenderProduct", RENDER_PRODUCT),
            ("ImagePublish", CAMERA_HELPER),
            ("CameraInfoPublish", CAMERA_INFO_HELPER),
        ])
        values.extend([
            ("RenderProduct.inputs:width", spec.width),
            ("RenderProduct.inputs:height", spec.height),
            ("ImagePublish.inputs:type", spec.helper_type),
        ])
        if spec.kind == SensorKind.DEPTH_CAMERA:
            values.append(("RenderProduct.inputs:renderProductPrim", spec.render_product))
        if spec.step > 1:
            values.extend([
                ("ImagePublish.inputs:frameSkipCount", spec.step - 1),
                ("CameraInfoPublish.inputs:frameSkipCount", spec.step - 1),
            ])
        connects.append((tick, "RenderProduct.inputs:execIn"))
        publishers = [("ImagePublish", spec.topic), ("CameraInfoPublish", spec.info_topic)]
    elif spec.kind in _LIDARS:
        nodes.extend([
            ("RunOnce", RUN_ONCE),
            ("RenderProduct", RENDER_PRODUCT),
            ("LidarPublish", LIDAR_HELPER),
        ])
        values.append(("LidarPublish.inputs:type", spec.helper_type))
        connects.extend([
            (tick, "RunOnce.inputs:execIn"),
            ("RunOnce.outputs:step", "RenderProduct.inputs:execIn"),
        ])
        publishers = [("LidarPublish", spec.topic)]
    else:
        if spec.trigger == "physics_step":
            nodes[0] = ("OnPhysicsStep", PHYSICS_STEP)
            tick = "OnPhysicsStep.outputs:step"
        if spec.step > 1:
            nodes.append(("Gate", SIMULATION_GATE))
            values.append(("Gate.inputs:step", spec.step))
            connects.append((tick, "Gate.inputs:execIn"))
            tick = "Gate.outputs:execOut"
        nodes.extend([("ReadSimTime", READ_SIM_TIME), ("ReadIMU", READ_IMU), ("ImuPublish", PUBLISH_IMU)])
        values.extend([
            ("ReadSimTime.inputs:resetOnStop", True),
            ("ReadIMU.inputs:imuPrim", spec.prim_path),
            # IsaacReadIMU's readGravity is deprecated in Isaac Sim 6.2
            # (isaacsim.sensors.physics.nodes 1.6.0). Leave it unset to keep
            # the default (True), which reports accelerometer specific force including gravity.
        ])
        connects.extend([
            (tick, "ReadIMU.inputs:execIn"),
            ("ReadIMU.outputs:execOut", "ImuPublish.inputs:execIn"),
            ("ReadIMU.outputs:angVel", "ImuPublish.inputs:angularVelocity"),
            ("ReadIMU.outputs:linAcc", "ImuPublish.inputs:linearAcceleration"),
            ("ReadIMU.outputs:orientation", "ImuPublish.inputs:orientation"),
            ("ReadSimTime.outputs:simulationTime", "ImuPublish.inputs:timeStamp"),
        ])
        publishers = [("ImuPublish", spec.topic)]

    uses_render_product = spec.kind in (*_CAMERAS, *_LIDARS)
    if uses_render_product:
        values.append(("RenderProduct.inputs:cameraPrim", spec.prim_path))

    qos_json = spec.qos.to_json()
    for node, topic in publishers:
        values.extend([
            (f"{node}.inputs:topicName", topic),
            (f"{node}.inputs:frameId", spec.frame_id),
            (f"{node}.inputs:qosProfile", qos_json),
        ])
        connects.append(("Context.outputs:context", f"{node}.inputs:context"))
        if uses_render_product:
            values.append((f"{node}.inputs:resetSimulationTimeOnStop", True))
            connects.extend([
                ("RenderProduct.outputs:execOut", f"{node}.inputs:execIn"),
                ("RenderProduct.outputs:renderProductPath", f"{node}.inputs:renderProductPath"),
            ])
    return nodes, values, connects


def apply_specs(
    specs: Iterable[PublishSpec], og: Any, *, graph_root: str = _GRAPH_ROOT
) -> list[str]:
    """Create and evaluate one OmniGraph per publisher spec."""
    if not graph_root.startswith("/"):
        raise ValueError(f"graph_root must be an absolute path: {graph_root!r}")

    paths = []
    for spec in specs:
        path = f"{graph_root.rstrip('/')}/{spec.name}"
        nodes, values, connects = graph_edits(spec)
        keys = og.Controller.Keys
        stages = og.GraphPipelineStage
        pipeline_stage = (
            stages.GRAPH_PIPELINE_STAGE_ONDEMAND
            if spec.trigger == "physics_step"
            else stages.GRAPH_PIPELINE_STAGE_SIMULATION
        )
        graph = og.Controller.edit(
            {"graph_path": path, "evaluator_name": "execution", "pipeline_stage": pipeline_stage},
            {keys.CREATE_NODES: nodes, keys.SET_VALUES: values, keys.CONNECT: connects},
        )[0]
        og.Controller.evaluate_sync(graph)
        paths.append(path)
    return paths


def setup_sensor_publishers(
    stage: "Usd.Stage",
    robot_prim: str,
    og: Any,
    *,
    namespace: str = "",
    graph_root: str = _GRAPH_ROOT,
    default_width: int = 1280,
    qos: QosProfile = RELIABLE_QOS,
) -> list[PublishSpec]:
    """Discover sensors, create their graphs, and return the publisher specs."""
    sensors = discover_sensors(stage, robot_prim, default_width=default_width)
    specs = build_specs(sensors, namespace=namespace, qos=qos)
    apply_specs(specs, og, graph_root=graph_root)
    return specs
