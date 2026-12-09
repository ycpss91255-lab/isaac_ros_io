"""Build the core ROS 2 OmniGraph using Isaac Sim's built-in command wiring.

The robot prim defines the subtree for joint discovery and startup warnings.
The controller's robotPath and the joint reader target the articulation root
on or below that prim. Articulation root discovery, joint discovery, and
startup warning scans traverse USD instance proxies.

As in Isaac Sim's own graphs, the trigger runs ROS2SubscribeJointState and
IsaacArticulationController directly. The subscriber connects jointNames,
positionCommand, velocityCommand, and effortCommand to the controller.
Commands pass through unchanged on every trigger step. The controller
leaves targets unchanged for NaN entries, and empty arrays before the first
message apply no command.

The default OnPhysicsStep trigger uses an on-demand graph (isaac#417).
Physics-step execution and a queue size of one favor fresh samples
(isaac#418). The host owns the physics rate. IsaacSimulationGate decimates
only /clock and /joint_states via publish_every_n_steps.
IsaacReadSimulationTime stamps both topics with simulation time.
IsaacReadJointState supplies stageMetersPerUnit to ROS2PublishJointState,
which publishes prismatic positions and velocities in SI.
With Newton active at attach, setup enables isaacsim.physics.newton.tensors
before installing the graph so IsaacReadJointState can access the Newton backend.

Drivers must send only the command field matching each joint's USD drive
mode and skip passive joints. IsaacArticulationController documents
prismatic position and velocity in metres and metres per second but applies
stage units. Drivers must use stage units for these targets on non-metre
stages and stage force/torque units for effort on non-SI stages. Drivers
must enforce authored maxJointVelocity limits on Newton, which ignores them.

At attach, warn about prismatic joints on non-metre stages, authored
velocity limits on Newton, and passive joints without DriveAPI. Engine
detection runs only at attach. If the engine getter raises an exception,
the module logger warns and treats the engine as unknown. Later engine
switches are not reflected.
"""

from __future__ import annotations

import logging
import math
import re
from collections.abc import Mapping
from dataclasses import dataclass, fields

from isaac_ros_io.drive_mode import JointMode, joint_modes

NODE_TYPES = {
    "physics_step": "isaacsim.core.nodes.OnPhysicsStep",
    "playback_tick": "omni.graph.action.OnPlaybackTick",
    "gate": "isaacsim.core.nodes.IsaacSimulationGate",
    "context": "isaacsim.ros2.bridge.ROS2Context",
    "sim_time": "isaacsim.core.nodes.IsaacReadSimulationTime",
    "clock": "isaacsim.ros2.bridge.ROS2PublishClock",
    "read_joints": "isaacsim.sensors.physics.IsaacReadJointState",
    "joint_states": "isaacsim.ros2.bridge.ROS2PublishJointState",
    "joint_command": "isaacsim.ros2.bridge.ROS2SubscribeJointState",
    "articulation": "isaacsim.core.nodes.IsaacArticulationController",
}
DEFAULT_GRAPH_PATH = "/IsaacRosIo/CoreGraph"

_LOGGER = logging.getLogger(__name__)
_TOPIC_NAME = re.compile(r"/?[A-Za-z_][A-Za-z0-9_]*(/[A-Za-z_][A-Za-z0-9_]*)*")
_TOPIC_FIELDS = ("clock_topic", "joint_states_topic", "joint_command_topic")


@dataclass(frozen=True)
class CoreIoConfig:
    """Settings for the core graph."""

    clock_topic: str = "clock"
    joint_states_topic: str = "joint_states"
    joint_command_topic: str = "joint_command"
    trigger: str = "physics_step"
    queue_size: int = 1
    publish_clock: bool = True
    publish_every_n_steps: int = 1
    graph_path: str = DEFAULT_GRAPH_PATH


def _validate_prim_path(path: str, field: str) -> None:
    if not (
        isinstance(path, str)
        and path.startswith("/")
        and all(part.isidentifier() for part in path[1:].split("/"))
    ):
        raise ValueError(f"{field} must be an absolute prim path: {path!r}")


def parse_core_config(config: Mapping) -> CoreIoConfig:
    """Validate and resolve the optional core_io settings."""

    overrides = config.get("core_io")
    if overrides is None:
        return CoreIoConfig()
    if not isinstance(overrides, Mapping):
        raise TypeError("core_io must be a mapping")

    allowed = {field.name for field in fields(CoreIoConfig)}
    for key in overrides:
        if key not in allowed:
            raise ValueError(f"Unknown core_io key: {key!r}")

    cfg = CoreIoConfig(**overrides)
    topics = []
    for field in _TOPIC_FIELDS:
        topic = getattr(cfg, field)
        if not isinstance(topic, str) or not _TOPIC_NAME.fullmatch(topic):
            raise ValueError(f"Invalid {field}: {topic!r}")
        topics.append(topic)
    if len(set(topics)) != len(topics):
        raise ValueError("Core I/O topics must be distinct")
    if cfg.trigger not in ("physics_step", "playback_tick"):
        raise ValueError(f"Invalid trigger: {cfg.trigger!r}")
    if isinstance(cfg.queue_size, bool) or not isinstance(cfg.queue_size, int) or cfg.queue_size < 1:
        raise ValueError(f"Invalid queue_size: {cfg.queue_size!r}")
    if not isinstance(cfg.publish_clock, bool):
        raise ValueError(f"Invalid publish_clock: {cfg.publish_clock!r}")
    steps = cfg.publish_every_n_steps
    if isinstance(steps, bool) or not isinstance(steps, int) or steps < 1:
        raise ValueError(f"Invalid publish_every_n_steps: {steps!r}")
    _validate_prim_path(cfg.graph_path, "graph_path")
    return cfg


def core_topics(cfg: CoreIoConfig) -> tuple[str, ...]:
    """Return the configured core I/O topics as absolute names."""
    topics = (cfg.joint_states_topic, cfg.joint_command_topic)
    if cfg.publish_clock:
        topics = (cfg.clock_topic, *topics)
    return tuple(topic if topic.startswith("/") else f"/{topic}" for topic in topics)


@dataclass(frozen=True)
class GraphSpec:
    """Describe an OmniGraph independently of the Kit runtime."""

    graph_path: str
    pipeline_stage: str
    nodes: tuple[tuple[str, str], ...]
    values: tuple[tuple[str, object], ...]
    targets: tuple[tuple[str, str], ...]
    connections: tuple[tuple[str, str], ...]
    command_joints: tuple[str, ...]


def build_core_graph_spec(
    robot_prim: str,
    modes: Mapping[str, JointMode],
    cfg: CoreIoConfig,
    *,
    articulation_root: str | None = None,
) -> GraphSpec:
    """Build the graph description from settings and classified joints."""

    _validate_prim_path(robot_prim, "robot_prim")
    if articulation_root is None:
        articulation_root = robot_prim
    _validate_prim_path(articulation_root, "articulation_root")
    command_joints = tuple(sorted(name for name, mode in modes.items() if mode != JointMode.PASSIVE))
    physics_step = cfg.trigger == "physics_step"
    exec_source = "tick.outputs:step" if physics_step else "tick.outputs:tick"

    nodes = [("tick", NODE_TYPES[cfg.trigger])]
    values = []
    connections = []
    publish_exec_source = exec_source
    if cfg.publish_every_n_steps > 1:
        nodes.append(("gate", NODE_TYPES["gate"]))
        values.append(("gate.inputs:step", cfg.publish_every_n_steps))
        connections.append((exec_source, "gate.inputs:execIn"))
        publish_exec_source = "gate.outputs:execOut"

    nodes.extend((name, NODE_TYPES[name]) for name in ("context", "sim_time", "read_joints"))
    connections.extend([
        (publish_exec_source, "read_joints.inputs:execIn"),
        ("read_joints.outputs:execOut", "joint_states.inputs:execIn"),
        ("sim_time.outputs:simulationTime", "joint_states.inputs:timeStamp"),
    ])
    connections.extend(
        (f"read_joints.outputs:{name}", f"joint_states.inputs:{name}")
        for name in (
            "jointNames", "jointPositions", "jointVelocities", "jointEfforts",
            "jointDofTypes", "stageMetersPerUnit",
        )
    )
    topics = {"joint_states": cfg.joint_states_topic}
    if cfg.publish_clock:
        topics["clock"] = cfg.clock_topic
        connections.extend([
            (publish_exec_source, "clock.inputs:execIn"),
            ("sim_time.outputs:simulationTime", "clock.inputs:timeStamp"),
        ])
    if command_joints:
        topics["joint_command"] = cfg.joint_command_topic
        nodes.append(("articulation", NODE_TYPES["articulation"]))
        connections.extend([
            (exec_source, "joint_command.inputs:execIn"),
            (exec_source, "articulation.inputs:execIn"),
        ])
        connections.extend(
            (f"joint_command.outputs:{name}", f"articulation.inputs:{name}")
            for name in ("jointNames", "positionCommand", "velocityCommand", "effortCommand")
        )
        values.append(("articulation.inputs:robotPath", articulation_root))
    for node, topic in topics.items():
        nodes.append((node, NODE_TYPES[node]))
        connections.append(("context.outputs:context", f"{node}.inputs:context"))
        values.extend([
            (f"{node}.inputs:topicName", topic),
            (f"{node}.inputs:queueSize", cfg.queue_size),
        ])

    return GraphSpec(
        graph_path=cfg.graph_path,
        pipeline_stage="on_demand" if physics_step else "simulation",
        nodes=tuple(nodes),
        values=tuple(values),
        targets=(("read_joints.inputs:prim", articulation_root),),
        connections=tuple(connections),
        command_joints=command_joints,
    )


def apply_graph(spec: GraphSpec, og, *, make_target=None):
    """Apply a graph description in one OmniGraph edit."""

    if make_target is None:
        import usdrt.Sdf

        def make_target(path):
            return [usdrt.Sdf.Path(path)]

    stages = og.GraphPipelineStage
    pipeline_stage = (
        stages.GRAPH_PIPELINE_STAGE_ONDEMAND
        if spec.pipeline_stage == "on_demand"
        else stages.GRAPH_PIPELINE_STAGE_SIMULATION
    )
    keys = og.Controller.Keys
    return og.Controller.edit(
        {
            "graph_path": spec.graph_path,
            "evaluator_name": "execution",
            "pipeline_stage": pipeline_stage,
        },
        {
            keys.CREATE_NODES: list(spec.nodes),
            keys.SET_VALUES: list(spec.values) + [
                (attr, make_target(path)) for attr, path in spec.targets
            ],
            keys.CONNECT: list(spec.connections),
        },
    )


def find_articulation_root(stage, robot_prim: str) -> str:
    """Return the robot path if it has ArticulationRootAPI.

    Otherwise, return the path of the sole descendant with the API,
    including descendants reached through instance proxies.
    """

    from pxr import Usd, UsdPhysics

    _validate_prim_path(robot_prim, "robot_prim")
    robot = stage.GetPrimAtPath(robot_prim)
    if not robot:
        raise ValueError(f"Robot prim does not exist: {robot_prim}")
    if robot.HasAPI(UsdPhysics.ArticulationRootAPI):
        return robot_prim

    roots = [
        str(prim.GetPath()) for prim in Usd.PrimRange(robot, Usd.TraverseInstanceProxies())
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI)
    ]
    if not roots:
        raise ValueError(f"No prim with ArticulationRootAPI under robot prim {robot_prim}")
    if len(roots) > 1:
        raise ValueError(
            f"Multiple articulation roots under robot prim {robot_prim}: {', '.join(roots)}"
        )
    return roots[0]


def _resolve_articulation_root(stage, articulation_root_path):
    from pxr import Sdf

    path = (
        Sdf.Path(articulation_root_path)
        if isinstance(articulation_root_path, str)
        else articulation_root_path
    )
    if not isinstance(path, Sdf.Path) or not path.IsAbsoluteRootOrPrimPath():
        raise ValueError(f"Invalid articulation root prim: {articulation_root_path!r}")
    root = stage.GetPrimAtPath(path)
    if not root:
        raise ValueError(f"Invalid articulation root prim: {articulation_root_path!r}")
    return root


def velocity_limits(stage, articulation_root_path) -> dict[str, float]:
    """Read finite, nonnegative authored velocity limits in their USD units.

    Include joints reached through instance proxies below the given root.
    """

    from pxr import Usd, UsdPhysics

    root = _resolve_articulation_root(stage, articulation_root_path)
    limits = {}
    for prim in Usd.PrimRange(root, Usd.TraverseInstanceProxies()):
        if not (prim.IsA(UsdPhysics.RevoluteJoint) or prim.IsA(UsdPhysics.PrismaticJoint)):
            continue

        attr = prim.GetAttribute("physxJoint:maxJointVelocity")
        if not attr or not attr.HasAuthoredValueOpinion():
            continue

        value = attr.Get()
        if value is not None and math.isfinite(value) and value >= 0:
            limits[prim.GetName()] = value
    return limits


def _active_physics_engine() -> str:
    from isaacsim.core.simulation_manager import SimulationManager

    return SimulationManager.get_active_physics_engine()


def _resolve_physics_engine(physics_engine) -> str | None:
    """Return the active engine, or log a warning and return None on failure."""
    get_engine = _active_physics_engine if physics_engine is None else physics_engine
    try:
        return get_engine()
    except Exception as exc:
        _LOGGER.warning(
            "Failed to detect the active physics engine: %s. "
            "The Newton tensor backend may not be enabled.",
            exc,
        )
        return None


def startup_warnings(
    stage, robot_prim, modes: Mapping[str, JointMode], *, physics_engine=None
) -> tuple[str, ...]:
    """Read USD and report command caveats for the engine active at attach.

    Scan the robot subtree, including instance proxies.
    If engine detection fails, log a warning and omit Newton-specific caveats.
    """

    from pxr import Usd, UsdGeom, UsdPhysics

    root = _resolve_articulation_root(stage, robot_prim)
    warnings = []
    meters_per_unit = UsdGeom.GetStageMetersPerUnit(stage)
    if not math.isclose(meters_per_unit, 1.0):
        prismatic_joints = sorted(
            prim.GetName() for prim in Usd.PrimRange(root, Usd.TraverseInstanceProxies())
            if prim.IsA(UsdPhysics.PrismaticJoint)
        )
        if prismatic_joints:
            warnings.append(
                f"Stage metersPerUnit={meters_per_unit:g}. IsaacArticulationController applies "
                "prismatic position and velocity targets in stage units, not metres and "
                f"metres per second, for {', '.join(prismatic_joints)}. "
                "/joint_states is published in SI."
            )

    engine = _resolve_physics_engine(physics_engine)
    if engine == "newton":
        limits = velocity_limits(stage, robot_prim)
        if limits:
            warnings.append(
                f"Newton does not apply maxJointVelocity for {', '.join(sorted(limits))}. "
                "PhysX applies it. The driver must limit velocity itself on Newton."
            )

    passive_joints = sorted(name for name, mode in modes.items() if mode == JointMode.PASSIVE)
    if passive_joints:
        warnings.append(
            f"Passive joints ({', '.join(passive_joints)}) have no DriveAPI and will not "
            "respond to /joint_command."
        )
    return tuple(warnings)


@dataclass
class CoreIo:
    """Hold the installed graph specification and its startup warnings."""

    spec: GraphSpec
    warnings: tuple[str, ...]


def setup_core_io(
    stage, robot_prim, config, *, og=None, make_target=None, logger=None,
    physics_engine=None, get_extension_manager=None,
) -> CoreIo:
    """Read the USD articulation, install the graph, and log startup warnings."""

    cfg = parse_core_config(config)
    articulation_root = find_articulation_root(stage, robot_prim)
    modes = joint_modes(stage, robot_prim)
    spec = build_core_graph_spec(robot_prim, modes, cfg, articulation_root=articulation_root)
    engine = _resolve_physics_engine(physics_engine)
    if engine == "newton":
        if get_extension_manager is None:
            import omni.kit.app

            get_extension_manager = omni.kit.app.get_app().get_extension_manager
        manager = get_extension_manager()
        ext = "isaacsim.physics.newton.tensors"
        if not manager.is_extension_enabled(ext) and not manager.set_extension_enabled_immediate(
            ext, True
        ):
            raise RuntimeError(f"Failed to enable required Newton extension {ext}")

    if og is None:
        import omni.graph.core as og

    apply_graph(spec, og, make_target=make_target)
    warnings = startup_warnings(stage, robot_prim, modes, physics_engine=lambda: engine)
    logger = _LOGGER if logger is None else logger
    for warning in warnings:
        logger.warning(warning)

    logger.info(
        "Core I/O graph %s (articulation_root=%s, clock=%s, joint_states=%s, joint_command=%s)"
        " with %d command joints",
        spec.graph_path, articulation_root, cfg.clock_topic, cfg.joint_states_topic,
        cfg.joint_command_topic,
        len(spec.command_joints),
    )
    return CoreIo(spec, warnings)
