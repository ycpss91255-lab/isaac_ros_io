"""Test core I/O graph construction and command routing without Kit."""

import logging
import math
import sys
from dataclasses import FrozenInstanceError, asdict
from importlib.util import find_spec
from types import MappingProxyType, ModuleType

import pytest

from isaac_ros_io import core_graph
from isaac_ros_io.drive_mode import JointMode


ROBOT = "/World/robot"
GRAPH = "/IsaacRosIo/CoreGraph"
LOGGER = "isaac_ros_io.core_graph"
WHEELS = ("wheel_left_joint", "wheel_right_joint")
MODES = {WHEELS[1]: JointMode.VELOCITY, "caster": JointMode.PASSIVE, WHEELS[0]: JointMode.VELOCITY}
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
DEFAULTS = {
    "clock_topic": "clock",
    "joint_states_topic": "joint_states",
    "joint_command_topic": "joint_command",
    "trigger": "physics_step",
    "queue_size": 1,
    "publish_clock": True,
    "publish_every_n_steps": 1,
    "graph_path": GRAPH,
}
TRIGGERS = [
    ("physics_step", "tick.outputs:step", "on_demand"),
    ("playback_tick", "tick.outputs:tick", "simulation"),
]


@pytest.mark.parametrize("config", [{}, {"core_io": None}, {"usd_path": object(), "other": 1}])
def test_parse_defaults(config):
    assert core_graph.DEFAULT_GRAPH_PATH == GRAPH
    assert asdict(core_graph.CoreIoConfig()) == DEFAULTS
    assert asdict(core_graph.parse_core_config(config)) == DEFAULTS


def test_parse_overrides():
    overrides = {
        "clock_topic": "/robot_1/clock",
        "joint_states_topic": "robot_1/state",
        "joint_command_topic": "_commands",
        "trigger": "playback_tick",
        "queue_size": 7,
        "publish_clock": False,
        "publish_every_n_steps": 4,
        "graph_path": "/Custom/Graph",
    }
    assert asdict(core_graph.parse_core_config({"core_io": MappingProxyType(overrides)})) == overrides


@pytest.mark.parametrize("field", ["clock_topic", "joint_states_topic", "joint_command_topic"])
@pytest.mark.parametrize("value", ["", "1abc", "a//b", "a/", 42, "a-b"])
def test_parse_rejects_invalid_topics(field, value):
    with pytest.raises(ValueError, match=field):
        core_graph.parse_core_config({"core_io": {field: value}})


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("trigger", "render"),
        ("queue_size", 0),
        ("queue_size", -1),
        ("queue_size", True),
        ("queue_size", 1.5),
        ("publish_clock", "yes"),
        ("publish_every_n_steps", 0),
        ("publish_every_n_steps", -1),
        ("publish_every_n_steps", True),
        ("publish_every_n_steps", 2.0),
        ("publish_every_n_steps", "2"),
        ("graph_path", "rel"),
        ("graph_path", "/"),
        ("graph_path", "/a/"),
        ("graph_path", 42),
    ],
)
def test_parse_rejects_invalid_options(field, value):
    with pytest.raises(ValueError, match=field):
        core_graph.parse_core_config({"core_io": {field: value}})


def test_parse_rejects_rate():
    with pytest.raises(ValueError, match="rate"):
        core_graph.parse_core_config({"core_io": {"rate": 60}})


def test_parse_rejects_non_mapping():
    with pytest.raises(TypeError):
        core_graph.parse_core_config({"core_io": []})


@pytest.mark.parametrize(
    ("field", "topic"),
    [("clock_topic", "joint_states"), ("clock_topic", "joint_command"),
     ("joint_states_topic", "joint_command")],
)
def test_parse_rejects_duplicate_topics(field, topic):
    with pytest.raises(ValueError):
        core_graph.parse_core_config({"core_io": {field: topic}})


@pytest.mark.parametrize(
    ("overrides", "expected"),
    [
        ({}, ("/clock", "/joint_states", "/joint_command")),
        ({"publish_clock": False}, ("/joint_states", "/joint_command")),
        (
            {"clock_topic": "/sim/clock", "joint_states_topic": "robot/joint_states"},
            ("/sim/clock", "/robot/joint_states", "/joint_command"),
        ),
    ],
    ids=["defaults", "clock_disabled", "mixed_names"],
)
def test_core_topics_returns_absolute_names_in_order(overrides, expected):
    assert core_graph.core_topics(core_graph.CoreIoConfig(**overrides)) == expected


def assert_wheel_graph(spec, trigger, exec_source, pipeline_stage):
    assert isinstance(spec, core_graph.GraphSpec)
    assert core_graph.NODE_TYPES == NODE_TYPES
    assert spec.graph_path == GRAPH
    assert spec.pipeline_stage == pipeline_stage
    expected_nodes = {
        **{name: node_type for name, node_type in NODE_TYPES.items()
           if name not in {"physics_step", "playback_tick", "gate"}},
        "tick": NODE_TYPES[trigger],
    }
    assert dict(spec.nodes) == expected_nodes
    assert len(spec.nodes) == len(expected_nodes)
    expected_connections = {
        (exec_source, f"{name}.inputs:execIn")
        for name in ("clock", "read_joints", "joint_command", "articulation")
    } | {
        ("context.outputs:context", f"{name}.inputs:context")
        for name in ("clock", "joint_states", "joint_command")
    } | {
        ("sim_time.outputs:simulationTime", "clock.inputs:timeStamp"),
        ("sim_time.outputs:simulationTime", "joint_states.inputs:timeStamp"),
        ("read_joints.outputs:execOut", "joint_states.inputs:execIn"),
    } | {
        (f"read_joints.outputs:{name}", f"joint_states.inputs:{name}")
        for name in (
            "jointNames", "jointPositions", "jointVelocities", "jointEfforts",
            "jointDofTypes", "stageMetersPerUnit",
        )
    }
    # Exact wiring excludes sensorTime and direct subscriber-to-controller connections.
    assert set(spec.connections) == expected_connections
    assert dict(spec.values) == {
        "clock.inputs:topicName": "clock",
        "clock.inputs:queueSize": 1,
        "joint_states.inputs:topicName": "joint_states",
        "joint_states.inputs:queueSize": 1,
        "joint_command.inputs:topicName": "joint_command",
        "joint_command.inputs:queueSize": 1,
        "articulation.inputs:robotPath": ROBOT,
        "articulation.inputs:jointNames": list(WHEELS),
    }
    assert spec.command_joints == WHEELS
    assert spec.targets == (("read_joints.inputs:prim", ROBOT),)


@pytest.mark.parametrize(("trigger", "exec_source", "pipeline_stage"), TRIGGERS)
def test_build_wheel_graph(trigger, exec_source, pipeline_stage):
    spec = core_graph.build_core_graph_spec(ROBOT, MODES, core_graph.CoreIoConfig(trigger=trigger))

    assert "gate" not in dict(spec.nodes)
    assert_wheel_graph(spec, trigger, exec_source, pipeline_stage)


@pytest.mark.parametrize(("trigger", "exec_source", "pipeline_stage"), TRIGGERS)
@pytest.mark.parametrize("publish_clock", [True, False])
def test_build_gates_publishers_by_step_count(trigger, exec_source, pipeline_stage, publish_clock):
    cfg = core_graph.CoreIoConfig(
        trigger=trigger, publish_clock=publish_clock, publish_every_n_steps=3,
    )
    spec = core_graph.build_core_graph_spec(ROBOT, MODES, cfg)
    nodes = dict(spec.nodes)
    connections = set(spec.connections)
    gate_output = "gate.outputs:execOut"

    assert spec.pipeline_stage == pipeline_stage
    assert nodes["gate"] == NODE_TYPES["gate"]
    assert dict(spec.values)["gate.inputs:step"] == 3
    assert (exec_source, "gate.inputs:execIn") in connections
    assert (gate_output, "read_joints.inputs:execIn") in connections
    assert (exec_source, "read_joints.inputs:execIn") not in connections
    assert ("read_joints.outputs:execOut", "joint_states.inputs:execIn") in connections
    assert (exec_source, "clock.inputs:execIn") not in connections
    if publish_clock:
        assert (gate_output, "clock.inputs:execIn") in connections
    else:
        assert "clock" not in nodes
        assert (gate_output, "clock.inputs:execIn") not in connections
    for node in ("joint_command", "articulation"):
        assert (exec_source, f"{node}.inputs:execIn") in connections
        assert (gate_output, f"{node}.inputs:execIn") not in connections


def test_build_mixed_graph_sorts_command_joints():
    modes = {
        "velocity": JointMode.VELOCITY,
        "position": JointMode.POSITION,
        "caster": JointMode.PASSIVE,
        "effort": JointMode.EFFORT,
    }
    spec = core_graph.build_core_graph_spec(ROBOT, modes, core_graph.CoreIoConfig())

    assert spec.command_joints == ("effort", "position", "velocity")
    assert dict(spec.values)["articulation.inputs:jointNames"] == list(spec.command_joints)


@pytest.mark.parametrize(
    ("modes", "publish_clock", "omitted"),
    [
        ({"caster": JointMode.PASSIVE}, True, {"joint_command", "articulation"}),
        (MODES, False, {"clock"}),
    ],
)
def test_build_omits_disabled_nodes(modes, publish_clock, omitted):
    cfg = core_graph.CoreIoConfig(publish_clock=publish_clock)
    full_spec = core_graph.build_core_graph_spec(ROBOT, MODES, core_graph.CoreIoConfig())
    spec = core_graph.build_core_graph_spec(ROBOT, modes, cfg)

    assert set(dict(spec.nodes)) == set(dict(full_spec.nodes)) - omitted
    assert set(spec.connections) == {
        (source, dest) for source, dest in full_spec.connections
        if {source.split(".")[0], dest.split(".")[0]}.isdisjoint(omitted)
    }
    assert dict(spec.values) == {
        attr: value for attr, value in full_spec.values if attr.split(".")[0] not in omitted
    }
    assert spec.command_joints == (() if "articulation" in omitted else WHEELS)


def test_build_uses_configured_topics_queue_and_path():
    cfg = core_graph.CoreIoConfig(
        clock_topic="/sim/clock",
        joint_states_topic="robot/state",
        joint_command_topic="/robot/command",
        queue_size=8,
        graph_path="/Custom/Graph",
    )
    spec = core_graph.build_core_graph_spec(ROBOT, MODES, cfg)
    values = dict(spec.values)

    assert spec.graph_path == "/Custom/Graph"
    for node, topic in [
        ("clock", "/sim/clock"),
        ("joint_states", "robot/state"),
        ("joint_command", "/robot/command"),
    ]:
        assert values[f"{node}.inputs:topicName"] == topic
        assert values[f"{node}.inputs:queueSize"] == 8


@pytest.mark.parametrize("robot_prim", ["relative", "", "/", "/robot/", 42])
def test_build_rejects_invalid_robot_prim(robot_prim):
    with pytest.raises(ValueError):
        core_graph.build_core_graph_spec(robot_prim, MODES, core_graph.CoreIoConfig())


class FakeController:
    class Keys:
        CREATE_NODES = object()
        SET_VALUES = object()
        CONNECT = object()

    def __init__(self):
        self.edit_calls = []
        self.edit_result = object()
        self.attributes = {}
        self.get_calls = []
        self.set_calls = []

    def edit(self, graph, edits):
        self.edit_calls.append((graph, edits))
        return self.edit_result

    def attribute(self, path):
        return path

    def get(self, attribute):
        self.get_calls.append(attribute)
        return self.attributes[attribute]

    def set(self, attribute, value):
        self.set_calls.append((attribute, value))
        self.attributes[attribute] = value


class FakeOg:
    class GraphPipelineStage:
        GRAPH_PIPELINE_STAGE_ONDEMAND = object()
        GRAPH_PIPELINE_STAGE_SIMULATION = object()

    def __init__(self):
        self.Controller = FakeController()


def assert_graph_edit(og, spec, pipeline_stage, target):
    keys = og.Controller.Keys
    assert og.Controller.edit_calls == [
        (
            {
                "graph_path": spec.graph_path,
                "evaluator_name": "execution",
                "pipeline_stage": pipeline_stage,
            },
            {
                keys.CREATE_NODES: list(spec.nodes),
                keys.SET_VALUES: list(spec.values) + [("read_joints.inputs:prim", target)],
                keys.CONNECT: list(spec.connections),
            },
        ),
    ]


@pytest.mark.parametrize(
    ("pipeline_stage", "enum_member"),
    [
        ("on_demand", "GRAPH_PIPELINE_STAGE_ONDEMAND"),
        ("simulation", "GRAPH_PIPELINE_STAGE_SIMULATION"),
    ],
)
def test_apply_graph_edits_once(pipeline_stage, enum_member):
    spec = core_graph.GraphSpec(
        graph_path="/Custom/Graph",
        pipeline_stage=pipeline_stage,
        nodes=(("read_joints", NODE_TYPES["read_joints"]),),
        values=(("joint_states.inputs:queueSize", 3),),
        targets=(("read_joints.inputs:prim", ROBOT),),
        connections=(("read_joints.outputs:execOut", "joint_states.inputs:execIn"),),
        command_joints=(),
    )
    og = FakeOg()
    target = object()
    converted_paths = []

    def make_target(path):
        converted_paths.append(path)
        return target

    result = core_graph.apply_graph(spec, og, make_target=make_target)

    assert result is og.Controller.edit_result
    assert converted_paths == [ROBOT]
    assert_graph_edit(og, spec, getattr(og.GraphPipelineStage, enum_member), target)


def test_apply_graph_default_target_requires_usdrt():
    if find_spec("usdrt") is not None:
        pytest.skip("usdrt is available")
    spec = core_graph.build_core_graph_spec(ROBOT, MODES, core_graph.CoreIoConfig())
    og = FakeOg()

    with pytest.raises(ImportError):
        core_graph.apply_graph(spec, og, make_target=None)

    assert og.Controller.edit_calls == []


COMMAND_FIELDS = ("positions", "velocities", "efforts")
RELAY_FIELDS = ("positionCommand", "velocityCommand", "effortCommand")
WHEEL_LIMIT = math.radians(719.635)
RELAY_LIMIT = 12.56


def assert_command_arrays(result, *, positions, velocities, efforts):
    expected = (positions, velocities, efforts)
    for field, expected_values in zip(COMMAND_FIELDS, expected, strict=True):
        actual = getattr(result, field)
        assert isinstance(actual, tuple)
        assert len(actual) == len(expected_values)
        for value, expected_value in zip(actual, expected_values, strict=True):
            assert isinstance(value, float)
            if expected_value is None:
                assert math.isnan(value)
            else:
                assert value == pytest.approx(expected_value)


def test_build_command_routes_modes_and_aligns_to_controller_order():
    result = core_graph.build_command(
        ["wheel", "caster", "arm", "unknown", "gripper"],
        [1.0, 2.0, 3.0, 4.0, 5.0],
        [6.0, 7.0, 8.0, 9.0, 10.0],
        [11.0, 12.0, 13.0, 14.0, 15.0],
        modes={
            "arm": JointMode.POSITION,
            "caster": JointMode.PASSIVE,
            "gripper": JointMode.EFFORT,
            "spare": JointMode.VELOCITY,
            "wheel": JointMode.VELOCITY,
        },
        command_joints=("arm", "gripper", "spare", "wheel"),
        velocity_limits={"arm": 0.1, "gripper": 0.1},
    )

    assert isinstance(result, core_graph.CommandResult)
    assert_command_arrays(
        result, positions=(3.0, None, None, None), velocities=(None, None, None, 6.0),
        efforts=(None, 15.0, None, None),
    )
    assert result.ignored == ("caster", "unknown")
    assert result.clamped == ()


@pytest.mark.parametrize("sample", [[], [math.nan]], ids=["empty", "nan"])
def test_build_command_preserves_missing_and_nan_samples(sample):
    result = core_graph.build_command(
        [WHEELS[0]], [], sample, [],
        modes=MODES, command_joints=WHEELS, velocity_limits={WHEELS[0]: WHEEL_LIMIT},
    )

    assert_command_arrays(result, positions=(None, None), velocities=(None, None), efforts=(None, None))
    assert result.clamped == ()
    assert result.ignored == ()


@pytest.mark.parametrize("field", COMMAND_FIELDS)
def test_build_command_rejects_mismatched_length(field):
    values = dict.fromkeys(COMMAND_FIELDS, [])
    values[field] = [1.0]

    with pytest.raises(ValueError, match=field):
        core_graph.build_command(WHEELS, **values, modes=MODES, command_joints=WHEELS, velocity_limits={})


def test_build_command_rejects_duplicate_names():
    with pytest.raises(ValueError):
        core_graph.build_command(
            [WHEELS[0], WHEELS[0]], [], [1.0, 2.0], [],
            modes=MODES, command_joints=WHEELS, velocity_limits={},
        )


@pytest.mark.parametrize(
    ("velocity", "limit", "expected", "clamped"),
    [
        (20.0, WHEEL_LIMIT, WHEEL_LIMIT, True),
        (-20.0, WHEEL_LIMIT, -WHEEL_LIMIT, True),
        (WHEEL_LIMIT, WHEEL_LIMIT, WHEEL_LIMIT, False),
        (20.0, None, 20.0, False),
        (math.inf, WHEEL_LIMIT, WHEEL_LIMIT, True),
        (-math.inf, WHEEL_LIMIT, -WHEEL_LIMIT, True),
        (20.0, 0.0, 0.0, True),
    ],
)
def test_build_command_clamps_velocity(velocity, limit, expected, clamped):
    wheel = WHEELS[0]
    result = core_graph.build_command(
        [wheel], [], [velocity], [],
        modes=MODES, command_joints=(wheel,), velocity_limits={} if limit is None else {wheel: limit},
    )

    assert_command_arrays(result, positions=(None,), velocities=(expected,), efforts=(None,))
    assert result.clamped == (((wheel, velocity, limit),) if clamped else ())
    assert result.ignored == ()


@pytest.mark.parametrize(
    ("velocity", "expected_velocity", "clamped"),
    [(0.5, 30.0, (("slider_velocity", 0.5, 0.3),)), (math.nan, None, ())],
    ids=["clamped", "nan"],
)
def test_build_command_converts_prismatic_targets_after_clamping(
    velocity, expected_velocity, clamped,
):
    joints = ("slider_position", "slider_velocity", "wheel", "slider_effort")
    result = core_graph.build_command(
        joints, [0.5, 0.0, 0.0, 0.0], [0.0, velocity, 3.0, 0.0], [0.0, 0.0, 0.0, 7.0],
        modes={
            "slider_position": JointMode.POSITION,
            "slider_velocity": JointMode.VELOCITY,
            "wheel": JointMode.VELOCITY,
            "slider_effort": JointMode.EFFORT,
        },
        command_joints=joints,
        velocity_limits={"slider_velocity": 0.3},
        unit_scales={"slider_position": 100.0, "slider_velocity": 100.0, "slider_effort": 100.0},
    )

    assert_command_arrays(
        result, positions=(50.0, None, None, None),
        velocities=(None, expected_velocity, 3.0, None), efforts=(None, None, None, 7.0),
    )
    assert result.clamped == clamped


def test_core_graph_data_classes_are_frozen():
    cfg = core_graph.CoreIoConfig()
    spec = core_graph.build_core_graph_spec(ROBOT, MODES, cfg)
    result = core_graph.build_command([], [], [], [], modes=MODES, command_joints=(), velocity_limits={})
    for instance, field in [(cfg, "trigger"), (spec, "nodes"), (result, "positions")]:
        with pytest.raises(FrozenInstanceError):
            setattr(instance, field, None)


def set_subscriber_outputs(og, names, positions=(), velocities=(), efforts=()):
    outputs = ("jointNames", *RELAY_FIELDS)
    for field, value in zip(outputs, (names, positions, velocities, efforts), strict=True):
        og.Controller.attributes[f"{GRAPH}/joint_command.outputs:{field}"] = (
            None if value is None else list(value)
        )


@pytest.fixture
def relay_and_og():
    og = FakeOg()
    relay = core_graph.CommandRelay(og, GRAPH, WHEELS, MODES, {WHEELS[0]: RELAY_LIMIT})
    return relay, og


@pytest.mark.parametrize("names", [[], None])
def test_relay_does_not_write_before_first_message(relay_and_og, names):
    relay, og = relay_and_og
    set_subscriber_outputs(og, names)

    relay.step()

    assert og.Controller.set_calls == []


@pytest.mark.parametrize("efforts", [[6.0, 7.0], None])
def test_relay_reads_subscriber_outputs_and_writes_controller_inputs(relay_and_og, efforts):
    relay, og = relay_and_og
    set_subscriber_outputs(
        og, [WHEELS[1], WHEELS[0]], positions=[4.0, 5.0],
        velocities=[2.0, 1.0], efforts=efforts,
    )

    relay.step(1 / 60)

    assert set(og.Controller.get_calls) == {
        f"{GRAPH}/joint_command.outputs:{field}" for field in ("jointNames", *RELAY_FIELDS)
    }
    assert len(og.Controller.set_calls) == 3
    assert dict(og.Controller.set_calls) == {
        f"{GRAPH}/articulation.inputs:positionCommand": [],
        f"{GRAPH}/articulation.inputs:velocityCommand": [1.0, 2.0],
        f"{GRAPH}/articulation.inputs:effortCommand": [],
    }


def test_relay_warns_and_skips_malformed_message(relay_and_og, caplog):
    relay, og = relay_and_og
    set_subscriber_outputs(og, WHEELS, velocities=[1.0])

    with caplog.at_level(logging.WARNING, logger=LOGGER):
        relay.step()

    assert og.Controller.set_calls == []
    assert warnings_from_relay(caplog)


def warnings_from_relay(caplog):
    return [
        record.getMessage() for record in caplog.records
        if record.name == LOGGER and record.levelno == logging.WARNING
    ]


def test_relay_warns_again_only_when_clamped_command_changes(relay_and_og, caplog):
    relay, og = relay_and_og
    wheel = WHEELS[0]
    with caplog.at_level(logging.WARNING, logger=LOGGER):
        set_subscriber_outputs(og, [wheel], velocities=[20.0])
        for _ in range(3):
            relay.step()

        messages = warnings_from_relay(caplog)
        assert len(messages) == 1
        assert wheel in messages[0] and "20" in messages[0] and f"{RELAY_LIMIT:g}" in messages[0]
        velocity_values = [
            value for attr, value in og.Controller.set_calls
            if attr == f"{GRAPH}/articulation.inputs:velocityCommand"
        ]
        assert len(velocity_values) == 3
        for values in velocity_values:
            assert isinstance(values, list)
            assert len(values) == 2
            assert values[0] == pytest.approx(RELAY_LIMIT)
            assert math.isnan(values[1])

        set_subscriber_outputs(og, [wheel], velocities=[-21.0])
        relay.step()
        relay.step()

    messages = warnings_from_relay(caplog)
    assert len(messages) == 2
    assert wheel in messages[1] and "-21" in messages[1] and f"{RELAY_LIMIT:g}" in messages[1]


@pytest.mark.parametrize(
    ("velocities", "warning_count"),
    [([20.0, 5.0, 20.0], 2), ([20.0, 20.0], 1)],
)
def test_relay_warns_again_after_unclamped_command(relay_and_og, caplog, velocities, warning_count):
    relay, og = relay_and_og
    wheel = WHEELS[0]
    with caplog.at_level(logging.WARNING, logger=LOGGER):
        for velocity in velocities:
            set_subscriber_outputs(og, [wheel], velocities=[velocity])
            relay.step()

    assert warnings_from_relay(caplog) == [
        f"Clamped velocity for joint {wheel} from 20 to limit {RELAY_LIMIT:g}"
    ] * warning_count


def test_relay_warns_once_per_ignored_joint(relay_and_og, caplog):
    relay, og = relay_and_og
    with caplog.at_level(logging.WARNING, logger=LOGGER):
        set_subscriber_outputs(og, ["caster"], velocities=[1.0])
        relay.step()
        relay.step()
        set_subscriber_outputs(og, ["caster", "unknown"], velocities=[1.0, 2.0])
        relay.step()
        relay.step()

    messages = warnings_from_relay(caplog)
    assert len(messages) == 2
    assert "caster" in messages[0]
    assert "unknown" in messages[1]


@pytest.fixture
def robot_stage():
    pytest.importorskip("pxr", reason="pxr (OpenUSD) is required for USD tests")
    from pxr import Usd, UsdGeom, UsdPhysics

    stage = Usd.Stage.CreateInMemory()
    robot = UsdGeom.Xform.Define(stage, ROBOT)
    UsdPhysics.ArticulationRootAPI.Apply(robot.GetPrim())
    return stage, UsdPhysics


def test_velocity_limits_reads_finite_authored_limits_under_root(robot_stage):
    from pxr import Sdf, UsdGeom

    stage, physics = robot_stage
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    for joint_type, path, value in [
        (physics.RevoluteJoint, f"{ROBOT}/{WHEELS[0]}", 719.635),
        (physics.RevoluteJoint, f"{ROBOT}/no_attribute", None),
        (physics.RevoluteJoint, f"{ROBOT}/unauthored", None),
        (physics.RevoluteJoint, f"{ROBOT}/unlimited", math.inf),
        (physics.RevoluteJoint, f"{ROBOT}/invalid_nan", math.nan),
        (physics.RevoluteJoint, f"{ROBOT}/negative", -1.0),
        (physics.RevoluteJoint, f"{ROBOT}/zero", 0.0),
        (physics.PrismaticJoint, f"{ROBOT}/slider", 0.5),
        (physics.FixedJoint, f"{ROBOT}/fixed", 3.0),
        (physics.RevoluteJoint, "/World/other/outside", 5.0),
    ]:
        prim = joint_type.Define(stage, path).GetPrim()
        if not path.endswith("/no_attribute"):
            attr = prim.CreateAttribute("physxJoint:maxJointVelocity", Sdf.ValueTypeNames.Float)
            if value is not None:
                attr.Set(value)

    assert core_graph.velocity_limits(stage, ROBOT) == pytest.approx(
        {WHEELS[0]: WHEEL_LIMIT, "slider": 0.5, "zero": 0.0}
    )


def test_velocity_limits_converts_prismatic_limits_to_meters(robot_stage):
    from pxr import Sdf, UsdGeom

    stage, physics = robot_stage
    UsdGeom.SetStageMetersPerUnit(stage, 0.01)
    for joint_type, name, limit in [
        (physics.PrismaticJoint, "slider", 100.0),
        (physics.RevoluteJoint, WHEELS[0], 719.635),
    ]:
        prim = joint_type.Define(stage, f"{ROBOT}/{name}").GetPrim()
        prim.CreateAttribute("physxJoint:maxJointVelocity", Sdf.ValueTypeNames.Float).Set(limit)

    assert core_graph.velocity_limits(stage, ROBOT) == pytest.approx(
        {"slider": 1.0, WHEELS[0]: WHEEL_LIMIT}
    )


def test_velocity_limits_rejects_invalid_root(robot_stage):
    stage, _ = robot_stage

    with pytest.raises(ValueError):
        core_graph.velocity_limits(stage, "/World/missing")


def test_stage_unit_scales_maps_prismatic_joints_to_stage_units(robot_stage):
    from pxr import UsdGeom

    stage, physics = robot_stage
    UsdGeom.SetStageMetersPerUnit(stage, 0.01)
    physics.PrismaticJoint.Define(stage, f"{ROBOT}/slider")
    physics.RevoluteJoint.Define(stage, f"{ROBOT}/wheel")
    physics.FixedJoint.Define(stage, f"{ROBOT}/fixed")
    physics.PrismaticJoint.Define(stage, "/World/other/outside")

    assert core_graph.stage_unit_scales(stage, ROBOT) == {"slider": 100.0}
    with pytest.raises(ValueError):
        core_graph.stage_unit_scales(stage, "/World/missing")


@pytest.fixture
def wheel_stage(robot_stage):
    from pxr import Sdf

    stage, physics = robot_stage
    for name in reversed(WHEELS):
        joint = physics.RevoluteJoint.Define(stage, f"{ROBOT}/{name}")
        drive = physics.DriveAPI.Apply(joint.GetPrim(), "angular")
        drive.CreateStiffnessAttr(0.0)
        drive.CreateDampingAttr(10.0)
    physics.RevoluteJoint.Define(stage, f"{ROBOT}/caster")
    left = stage.GetPrimAtPath(f"{ROBOT}/{WHEELS[0]}")
    left.CreateAttribute("physxJoint:maxJointVelocity", Sdf.ValueTypeNames.Float).Set(719.635)
    return stage


def test_setup_core_io_applies_graph_and_retains_subscription(wheel_stage, caplog):
    og = FakeOg()
    callbacks = []
    handle = object()

    def subscribe_step(callback):
        callbacks.append(callback)
        return handle

    with caplog.at_level(logging.INFO, logger=LOGGER):
        core = core_graph.setup_core_io(
            wheel_stage, ROBOT, {}, og=og, subscribe_step=subscribe_step,
            make_target=lambda path: ["T:" + path],
        )

    assert isinstance(core, core_graph.CoreIo)
    assert_wheel_graph(core.spec, "physics_step", "tick.outputs:step", "on_demand")
    assert_graph_edit(
        og, core.spec, og.GraphPipelineStage.GRAPH_PIPELINE_STAGE_ONDEMAND, ["T:" + ROBOT]
    )
    assert isinstance(core.relay, core_graph.CommandRelay)
    assert core.subscription is handle
    assert callbacks == [core.relay.step]

    set_subscriber_outputs(og, WHEELS, velocities=[20.0, 20.0])
    callbacks[0]()
    values = og.Controller.attributes[f"{GRAPH}/articulation.inputs:velocityCommand"]
    assert values == pytest.approx([WHEEL_LIMIT, 20.0])

    info = " ".join(record.getMessage() for record in caplog.records if record.levelno == logging.INFO)
    for value in (GRAPH, "clock", "joint_states", "joint_command", "2"):
        assert value in info


def test_setup_core_io_writes_prismatic_commands_in_stage_units(robot_stage, caplog):
    from pxr import Sdf, UsdGeom

    stage, physics = robot_stage
    UsdGeom.SetStageMetersPerUnit(stage, 0.01)
    for joint_type, name, instance, stiffness, damping in [
        (physics.PrismaticJoint, "slider_position", "linear", 10.0, 0.0),
        (physics.PrismaticJoint, "slider_velocity", "linear", 0.0, 10.0),
        (physics.RevoluteJoint, "hinge_position", "angular", 10.0, 0.0),
        (physics.RevoluteJoint, "hinge_velocity", "angular", 0.0, 10.0),
    ]:
        prim = joint_type.Define(stage, f"{ROBOT}/{name}").GetPrim()
        drive = physics.DriveAPI.Apply(prim, instance)
        drive.CreateStiffnessAttr(stiffness)
        drive.CreateDampingAttr(damping)
    slider = stage.GetPrimAtPath(f"{ROBOT}/slider_velocity")
    slider.CreateAttribute("physxJoint:maxJointVelocity", Sdf.ValueTypeNames.Float).Set(30.0)

    og = FakeOg()
    callbacks = []
    handle = object()

    def subscribe_step(callback):
        callbacks.append(callback)
        return handle

    core = core_graph.setup_core_io(
        stage, ROBOT, {}, og=og, subscribe_step=subscribe_step,
        make_target=lambda path: ["T:" + path],
    )

    assert core.spec.command_joints == (
        "hinge_position", "hinge_velocity", "slider_position", "slider_velocity",
    )
    step, = callbacks
    names = ["slider_velocity", "slider_position", "hinge_velocity", "hinge_position"]
    attrs = og.Controller.attributes
    with caplog.at_level(logging.WARNING, logger=LOGGER):
        for velocity, expected in [(0.2, 20.0), (0.5, 30.0)]:
            set_subscriber_outputs(
                og, names, positions=[0.0, 0.25, 0.0, 1.5], velocities=[velocity, 0.0, 3.0, 0.0],
            )
            step()

            assert attrs[f"{GRAPH}/articulation.inputs:positionCommand"] == pytest.approx(
                [1.5, math.nan, 25.0, math.nan], nan_ok=True,
            )
            assert attrs[f"{GRAPH}/articulation.inputs:velocityCommand"] == pytest.approx(
                [math.nan, 3.0, math.nan, expected], nan_ok=True,
            )
            if velocity == 0.2:
                assert warnings_from_relay(caplog) == []

    message, = warnings_from_relay(caplog)
    assert "slider_velocity" in message and "0.5" in message and "0.3" in message


def test_setup_core_io_registers_pre_step_callback_by_default(wheel_stage, monkeypatch):
    calls = []
    pre_step = object()

    class SimulationEvent:
        PHYSICS_PRE_STEP = pre_step

    class SimulationManager:
        @staticmethod
        def register_callback(callback, *, event, **kwargs):
            calls.append((callback, event))
            return 7

    def get_physx_interface():
        pytest.fail("Default relay subscription used omni.physx")

    isaacsim = ModuleType("isaacsim")
    isaacsim.core = ModuleType("isaacsim.core")
    simulation_manager = ModuleType("isaacsim.core.simulation_manager")
    isaacsim.core.simulation_manager = simulation_manager
    simulation_manager.SimulationEvent = SimulationEvent
    simulation_manager.SimulationManager = SimulationManager
    omni = ModuleType("omni")
    omni.physx = ModuleType("omni.physx")
    omni.physx.get_physx_interface = get_physx_interface
    for module in (isaacsim, isaacsim.core, simulation_manager, omni, omni.physx):
        monkeypatch.setitem(sys.modules, module.__name__, module)

    og = FakeOg()
    core = core_graph.setup_core_io(
        wheel_stage, ROBOT, {}, og=og, make_target=lambda path: ["T:" + path],
    )

    assert calls == [(core.relay.step, pre_step)]
    assert core.subscription == 7

    set_subscriber_outputs(og, WHEELS, velocities=[20.0, 2.0])
    callback, _ = calls[0]
    callback(1 / 60, object())
    values = og.Controller.attributes[f"{GRAPH}/articulation.inputs:velocityCommand"]
    assert values == pytest.approx([WHEEL_LIMIT, 2.0])


def test_setup_core_io_skips_subscription_for_all_passive_joints(robot_stage):
    stage, physics = robot_stage
    physics.RevoluteJoint.Define(stage, f"{ROBOT}/caster")
    og = FakeOg()

    def subscribe_step(callback):
        pytest.fail("All-passive graph registered a physics-step callback")

    core = core_graph.setup_core_io(
        stage, ROBOT, {}, og=og, subscribe_step=subscribe_step,
        make_target=lambda path: ["T:" + path],
    )

    assert core.spec.command_joints == ()
    assert core.relay is None
    assert core.subscription is None
    assert_graph_edit(
        og, core.spec, og.GraphPipelineStage.GRAPH_PIPELINE_STAGE_ONDEMAND, ["T:" + ROBOT]
    )


def test_setup_core_io_rejects_invalid_config_before_accessing_graph():
    class UntouchedOg:
        def __getattr__(self, name):
            pytest.fail(f"Graph API accessed before config validation: {name}")

    with pytest.raises(ValueError, match="rate"):
        core_graph.setup_core_io(object(), ROBOT, {"core_io": {"rate": 60}}, og=UntouchedOg())
