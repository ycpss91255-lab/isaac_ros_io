"""Build the core ROS 2 OmniGraph and relay joint commands.

Node types were verified against nvcr.io/nvidia/isaac-sim:6.2.0.1.
The ROS 2 context, publishers and subscriber retain their
isaacsim.ros2.bridge.* type names in the isaacsim.ros2.nodes extension.
The trigger defaults to isaacsim.core.nodes.OnPhysicsStep, and playback
can use omni.graph.action.OnPlaybackTick. The trigger runs the clock
publisher, isaacsim.sensors.physics.IsaacReadJointState, and, for driven
joints, the command subscriber and IsaacArticulationController. The joint
reader feeds the joint state publisher. The graph wires
IsaacReadJointState.outputs:stageMetersPerUnit into ROS2PublishJointState
so Isaac publishes prismatic positions and velocities in SI on /joint_states.

OnPhysicsStep fires in an on-demand graph (isaac#417). Physics-step
execution and a queue size of one keep I/O aligned with physics and
favor fresh samples over backlogs (isaac#418). The Isaac host owns the
physics rate, so there is no Hz rate key. With publish_every_n_steps
greater than one, IsaacSimulationGate decimates /clock and /joint_states
while commands still apply on every trigger step.
IsaacReadSimulationTime stamps /clock and /joint_states with simulation
time so ROS nodes can share that time via use_sim_time.

The subscriber feeds a Python relay that runs on SimulationManager
PHYSICS_PRE_STEP. A static joint list lets the relay drop passive and unknown
joints and route each joint's own control field. NaN leaves the target
unchanged.

ROS commands use SI (rad, rad/s and N·m for revolute joints, and m, m/s
and N for prismatic joints). The relay clamps velocity in SI against
velocity_limits and warns when a limit is exceeded.
IsaacArticulationController passes targets to Articulation.set_dof_*_targets
in stage units. After clamping, the relay divides prismatic position and
velocity by metersPerUnit and leaves revolute targets unchanged.

Effort passes through unconverted. Converting either revolute torque or
prismatic force would require kilogramsPerUnit and metersPerUnit. Effort
is already in SI on meter-kilogram stages. On other stages the controller
interprets the values in the stage's force and torque units.
"""

from __future__ import annotations

import logging
import math
import re
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, fields

from isaac_ros_io.drive_mode import JointMode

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
_COMMAND_FIELDS = ("positionCommand", "velocityCommand", "effortCommand")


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
    robot_prim: str, modes: Mapping[str, JointMode], cfg: CoreIoConfig
) -> GraphSpec:
    """Build the graph description from settings and classified joints."""

    _validate_prim_path(robot_prim, "robot_prim")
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
        values.extend([
            ("articulation.inputs:robotPath", robot_prim),
            ("articulation.inputs:jointNames", list(command_joints)),
        ])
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
        targets=(("read_joints.inputs:prim", robot_prim),),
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


def stage_unit_scales(stage, articulation_root_path) -> dict[str, float]:
    """Read SI-to-stage position and velocity scales for prismatic joints."""

    from pxr import Usd, UsdGeom, UsdPhysics

    root = _resolve_articulation_root(stage, articulation_root_path)
    scale = 1.0 / UsdGeom.GetStageMetersPerUnit(stage)
    return {
        prim.GetName(): scale
        for prim in Usd.PrimRange(root)
        if prim.IsA(UsdPhysics.PrismaticJoint)
    }


def velocity_limits(stage, articulation_root_path) -> dict[str, float]:
    """Convert finite authored limits from deg/s or stage units/s to SI."""

    from pxr import Usd, UsdGeom, UsdPhysics

    root = _resolve_articulation_root(stage, articulation_root_path)
    meters_per_unit = UsdGeom.GetStageMetersPerUnit(stage)
    limits = {}
    for prim in Usd.PrimRange(root):
        revolute = prim.IsA(UsdPhysics.RevoluteJoint)
        if not revolute and not prim.IsA(UsdPhysics.PrismaticJoint):
            continue

        attr = prim.GetAttribute("physxJoint:maxJointVelocity")
        if not attr or not attr.HasAuthoredValueOpinion():
            continue

        value = attr.Get()
        if value is not None and math.isfinite(value) and value >= 0:
            limits[prim.GetName()] = math.radians(value) if revolute else value * meters_per_unit
    return limits


@dataclass(frozen=True)
class CommandResult:
    """Commands aligned to controller joint order, with clamp and ignore records."""

    positions: tuple[float, ...]
    velocities: tuple[float, ...]
    efforts: tuple[float, ...]
    clamped: tuple[tuple[str, float, float], ...]
    ignored: tuple[str, ...]


def build_command(
    names: Sequence[str],
    positions: Sequence[float],
    velocities: Sequence[float],
    efforts: Sequence[float],
    *,
    modes: Mapping[str, JointMode],
    command_joints: Sequence[str],
    velocity_limits: Mapping[str, float],
    unit_scales: Mapping[str, float] | None = None,
) -> CommandResult:
    """Route commands, clamp velocities in SI, then scale position and velocity targets."""

    for field, samples in (("positions", positions), ("velocities", velocities), ("efforts", efforts)):
        if len(samples) not in (0, len(names)):
            raise ValueError(f"{field} must be empty or match the number of joint names")
    if len(set(names)) != len(names):
        raise ValueError("Duplicate joint names in command")

    joint_indices = {name: index for index, name in enumerate(command_joints)}
    position_targets = [math.nan] * len(command_joints)
    velocity_targets = [math.nan] * len(command_joints)
    effort_targets = [math.nan] * len(command_joints)
    routes = {
        JointMode.POSITION: (positions, position_targets),
        JointMode.VELOCITY: (velocities, velocity_targets),
        JointMode.EFFORT: (efforts, effort_targets),
    }
    clamped = []
    ignored = []
    for index, name in enumerate(names):
        mode = modes.get(name)
        if name not in joint_indices or mode not in routes:
            ignored.append(name)
            continue
        samples, targets = routes[mode]
        if len(samples) == 0:
            continue

        value = float(samples[index])
        if mode == JointMode.VELOCITY:
            limit = velocity_limits.get(name)
            if limit is not None and abs(value) > limit:
                clamped.append((name, value, limit))
                value = math.copysign(limit, value)
        if unit_scales is not None and mode in (JointMode.POSITION, JointMode.VELOCITY):
            value *= unit_scales.get(name, 1.0)
        targets[joint_indices[name]] = value

    return CommandResult(
        tuple(position_targets), tuple(velocity_targets), tuple(effort_targets),
        tuple(clamped), tuple(ignored),
    )


class CommandRelay:
    """Move subscriber data into the controller on physics steps."""

    def __init__(
        self, og, graph_path, command_joints, modes, velocity_limits, logger=None, *,
        unit_scales=None,
    ):
        self._controller = og.Controller
        self._graph_path = graph_path
        self._command_joints = command_joints
        self._modes = modes
        self._velocity_limits = velocity_limits
        self._unit_scales = unit_scales
        self._logger = _LOGGER if logger is None else logger
        self._last_warned_velocity: dict[str, float] = {}
        self._warned_ignored: set[str] = set()

    def step(self, *_args):
        """Route the current subscriber outputs and write valid commands."""

        controller = self._controller
        prefix = f"{self._graph_path}/joint_command.outputs:"
        names = controller.get(controller.attribute(f"{prefix}jointNames"))
        if names is None or len(names) == 0:
            return

        samples = []
        for field in _COMMAND_FIELDS:
            values = controller.get(controller.attribute(f"{prefix}{field}"))
            samples.append(() if values is None else values)

        try:
            result = build_command(
                names, *samples, modes=self._modes, command_joints=self._command_joints,
                velocity_limits=self._velocity_limits,
                unit_scales=self._unit_scales,
            )
        except ValueError as exc:
            self._logger.warning("Invalid joint command: %s", exc)
            return

        clamped_joints = {joint for joint, _, _ in result.clamped}
        for joint in names:
            if joint not in clamped_joints:
                self._last_warned_velocity.pop(joint, None)

        for joint, commanded, limit in result.clamped:
            if self._last_warned_velocity.get(joint) != commanded:
                self._logger.warning("Clamped velocity for joint %s from %g to limit %g", joint, commanded, limit)
                self._last_warned_velocity[joint] = commanded
        for joint in result.ignored:
            if joint not in self._warned_ignored:
                self._logger.warning("Ignored command for passive or unknown joint %s", joint)
                self._warned_ignored.add(joint)

        for field, values in zip(_COMMAND_FIELDS, (result.positions, result.velocities, result.efforts)):
            attr = controller.attribute(f"{self._graph_path}/articulation.inputs:{field}")
            controller.set(attr, list(values) if any(not math.isnan(value) for value in values) else [])


@dataclass
class CoreIo:
    """Hold the graph, relay, and callback registration result.

    SimulationManager.register_callback holds the bound method's instance
    through a weak reference. The CoreIo retained by attach keeps the relay
    alive. subscription is the integer callback ID from SimulationManager
    or the return value from the injected subscribe_step.
    """

    spec: GraphSpec
    relay: CommandRelay | None
    subscription: object | None


def setup_core_io(
    stage, robot_prim, config, *, og=None, subscribe_step=None, make_target=None, logger=None
) -> CoreIo:
    """Read the USD articulation, install the graph, and register its relay.

    The default PHYSICS_PRE_STEP registration uses omni.physics.core's
    subscribe_physics_on_step_events, which PhysX and Newton both implement.
    It fires only after SimulationManager creates its simulation view when
    play starts.
    """

    from isaac_ros_io.drive_mode import joint_modes

    cfg = parse_core_config(config)
    modes = joint_modes(stage, robot_prim)
    limits = velocity_limits(stage, robot_prim)
    scales = stage_unit_scales(stage, robot_prim)
    spec = build_core_graph_spec(robot_prim, modes, cfg)
    if og is None:
        import omni.graph.core as og

    apply_graph(spec, og, make_target=make_target)
    logger = _LOGGER if logger is None else logger
    relay = subscription = None
    if spec.command_joints:
        relay = CommandRelay(
            og, spec.graph_path, spec.command_joints, modes, limits, logger=logger,
            unit_scales=scales,
        )
        if subscribe_step is None:
            from isaacsim.core.simulation_manager import SimulationEvent, SimulationManager

            def subscribe_step(callback):
                return SimulationManager.register_callback(
                    callback, event=SimulationEvent.PHYSICS_PRE_STEP
                )
        subscription = subscribe_step(relay.step)

    logger.info(
        "Core I/O graph %s (clock=%s, joint_states=%s, joint_command=%s) with %d command joints",
        spec.graph_path, cfg.clock_topic, cfg.joint_states_topic, cfg.joint_command_topic,
        len(spec.command_joints),
    )
    return CoreIo(spec, relay, subscription)
