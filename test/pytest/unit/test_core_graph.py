"""Test core I/O graph construction and startup warnings without Kit."""

import logging
import math
import sys
from dataclasses import FrozenInstanceError, asdict, fields
from importlib.util import find_spec
from types import MappingProxyType, ModuleType
from unittest.mock import Mock

import pytest

from isaac_ros_io import core_graph
from isaac_ros_io.drive_mode import JointMode, joint_modes


ROBOT = "/World/robot"
ARTICULATION_ROOT = f"{ROBOT}/Geometry/base_footprint/base_link"
INSTANCED_ROOT = f"{ROBOT}/inst/base_link"
INSTANCED_MODES = {
    "arm_position": JointMode.POSITION,
    "arm_velocity": JointMode.VELOCITY,
    "slider": JointMode.POSITION,
}
JOINT_SCOPE = f"{ROBOT}/Physics"
GRAPH = "/IsaacRosIo/CoreGraph"
LOGGER = "isaac_ros_io.core_graph"
NEWTON_TENSORS = "isaacsim.physics.newton.tensors"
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
COMMAND_CONNECTIONS = {
    (f"joint_command.outputs:{port}", f"articulation.inputs:{port}")
    for port in ("jointNames", "positionCommand", "velocityCommand", "effortCommand")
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


def assert_wheel_graph(spec, trigger, exec_source, pipeline_stage, *, articulation_root=ROBOT):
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
    assert set(spec.connections) == expected_connections | COMMAND_CONNECTIONS
    assert dict(spec.values) == {
        "clock.inputs:topicName": "clock",
        "clock.inputs:queueSize": 1,
        "joint_states.inputs:topicName": "joint_states",
        "joint_states.inputs:queueSize": 1,
        "joint_command.inputs:topicName": "joint_command",
        "joint_command.inputs:queueSize": 1,
        "articulation.inputs:robotPath": articulation_root,
    }
    assert spec.command_joints == WHEELS
    assert spec.targets == (("read_joints.inputs:prim", articulation_root),)


@pytest.mark.parametrize(("trigger", "exec_source", "pipeline_stage"), TRIGGERS)
def test_build_wheel_graph(trigger, exec_source, pipeline_stage):
    spec = core_graph.build_core_graph_spec(ROBOT, MODES, core_graph.CoreIoConfig(trigger=trigger))

    assert "gate" not in dict(spec.nodes)
    assert_wheel_graph(spec, trigger, exec_source, pipeline_stage)


def test_build_targets_explicit_articulation_root():
    spec = core_graph.build_core_graph_spec(
        ROBOT, MODES, core_graph.CoreIoConfig(), articulation_root=ARTICULATION_ROOT,
    )

    assert_wheel_graph(spec, *TRIGGERS[0], articulation_root=ARTICULATION_ROOT)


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
    assert COMMAND_CONNECTIONS <= connections
    assert "articulation.inputs:jointNames" not in dict(spec.values)
    assert dict(spec.values)["articulation.inputs:robotPath"] == ROBOT
    for node in ("joint_command", "articulation"):
        dest = f"{node}.inputs:execIn"
        assert {source for source, target in connections if target == dest} == {exec_source}


def test_build_mixed_graph_sorts_command_joints():
    modes = {
        "velocity": JointMode.VELOCITY,
        "position": JointMode.POSITION,
        "caster": JointMode.PASSIVE,
        "effort": JointMode.EFFORT,
    }
    spec = core_graph.build_core_graph_spec(ROBOT, modes, core_graph.CoreIoConfig())

    assert spec.command_joints == ("effort", "position", "velocity")
    assert "articulation.inputs:jointNames" not in dict(spec.values)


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


@pytest.mark.parametrize("articulation_root", ["relative", "", "/", "/robot/", 42])
def test_build_rejects_invalid_articulation_root(articulation_root):
    with pytest.raises(ValueError, match="articulation_root"):
        core_graph.build_core_graph_spec(
            ROBOT, MODES, core_graph.CoreIoConfig(), articulation_root=articulation_root,
        )


class FakeController:
    class Keys:
        CREATE_NODES = object()
        SET_VALUES = object()
        CONNECT = object()

    def __init__(self):
        self.edit_calls = []
        self.edit_result = object()

    def edit(self, graph, edits):
        self.edit_calls.append((graph, edits))
        return self.edit_result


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


def test_core_graph_data_classes_are_frozen():
    cfg = core_graph.CoreIoConfig()
    spec = core_graph.build_core_graph_spec(ROBOT, MODES, cfg)
    for instance, field in [(cfg, "trigger"), (spec, "nodes")]:
        with pytest.raises(FrozenInstanceError):
            setattr(instance, field, None)


@pytest.fixture
def robot_stage_without_root():
    pytest.importorskip("pxr", reason="pxr (OpenUSD) is required for USD tests")
    from pxr import Usd, UsdGeom, UsdPhysics

    stage = Usd.Stage.CreateInMemory()
    UsdGeom.Xform.Define(stage, ROBOT)
    return stage, UsdPhysics


@pytest.fixture
def robot_stage(robot_stage_without_root):
    stage, physics = robot_stage_without_root
    physics.ArticulationRootAPI.Apply(stage.GetPrimAtPath(ROBOT))
    return stage, physics


@pytest.fixture
def nested_articulation_stage(robot_stage_without_root):
    from pxr import UsdGeom

    stage, physics = robot_stage_without_root
    base_link = UsdGeom.Xform.Define(stage, ARTICULATION_ROOT).GetPrim()
    physics.RigidBodyAPI.Apply(base_link)
    physics.ArticulationRootAPI.Apply(base_link)
    UsdGeom.Scope.Define(stage, JOINT_SCOPE)
    return stage, physics


@pytest.fixture
def instanced_arm_stage(robot_stage_without_root):
    from pxr import Sdf, UsdGeom

    stage, physics = robot_stage_without_root
    UsdGeom.SetStageMetersPerUnit(stage, 0.01)
    asset = "/Prototypes/Arm"
    UsdGeom.Xform.Define(stage, asset)
    root = UsdGeom.Xform.Define(stage, f"{asset}/base_link").GetPrim()
    physics.RigidBodyAPI.Apply(root)
    physics.ArticulationRootAPI.Apply(root)

    for joint_type, name, axis, stiffness, damping in [
        (physics.RevoluteJoint, "arm_position", "angular", 100.0, 10.0),
        (physics.RevoluteJoint, "arm_velocity", "angular", 0.0, 5.0),
        (physics.PrismaticJoint, "slider", "linear", 50.0, 0.0),
    ]:
        joint = joint_type.Define(stage, f"{root.GetPath()}/{name}").GetPrim()
        drive = physics.DriveAPI.Apply(joint, axis)
        drive.CreateStiffnessAttr(stiffness)
        drive.CreateDampingAttr(damping)
        if name == "slider":
            joint.CreateAttribute("physxJoint:maxJointVelocity", Sdf.ValueTypeNames.Float).Set(0.5)

    instance = UsdGeom.Xform.Define(stage, f"{ROBOT}/inst").GetPrim()
    instance.GetReferences().AddInternalReference(asset)
    instance.SetInstanceable(True)
    assert instance.IsInstance()
    assert stage.GetPrimAtPath(INSTANCED_ROOT).IsInstanceProxy()
    return stage


def test_find_articulation_root_prefers_robot_prim(robot_stage):
    stage, physics = robot_stage
    physics.ArticulationRootAPI.Apply(stage.DefinePrim(ARTICULATION_ROOT, "Xform"))

    assert core_graph.find_articulation_root(stage, ROBOT) == ROBOT


def test_find_articulation_root_finds_nested_root(wheel_stage):
    assert core_graph.find_articulation_root(wheel_stage, ROBOT) == ARTICULATION_ROOT


def test_find_articulation_root_descends_instance_proxies(instanced_arm_stage):
    assert core_graph.find_articulation_root(instanced_arm_stage, ROBOT) == INSTANCED_ROOT


@pytest.mark.parametrize("root_path", [INSTANCED_ROOT, ROBOT], ids=["proxy-root", "robot"])
def test_joint_discovery_descends_instance_proxies(instanced_arm_stage, root_path):
    assert joint_modes(instanced_arm_stage, root_path) == INSTANCED_MODES
    assert core_graph.velocity_limits(instanced_arm_stage, root_path) == {"slider": 0.5}


def test_find_articulation_root_rejects_missing_robot_prim(robot_stage):
    stage, _ = robot_stage
    path = "/World/missing"

    with pytest.raises(ValueError, match=f"Robot prim does not exist: {path}"):
        core_graph.find_articulation_root(stage, path)


def test_find_articulation_root_rejects_missing_api(robot_stage_without_root):
    stage, _ = robot_stage_without_root

    with pytest.raises(ValueError, match=f"No prim with ArticulationRootAPI under robot prim {ROBOT}"):
        core_graph.find_articulation_root(stage, ROBOT)


def test_find_articulation_root_lists_multiple_roots(nested_articulation_stage):
    stage, physics = nested_articulation_stage
    other_root = f"{ROBOT}/Geometry/other_base_link"
    physics.ArticulationRootAPI.Apply(stage.DefinePrim(other_root, "Xform"))

    with pytest.raises(ValueError, match=f"Multiple articulation roots under robot prim {ROBOT}:") as exc:
        core_graph.find_articulation_root(stage, ROBOT)

    assert ARTICULATION_ROOT in str(exc.value)
    assert other_root in str(exc.value)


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

    limits = core_graph.velocity_limits(stage, ROBOT)
    assert isinstance(limits, dict)
    assert limits.keys() == {WHEELS[0], "slider", "zero"}


def test_velocity_limits_rejects_invalid_root(robot_stage):
    stage, _ = robot_stage

    with pytest.raises(ValueError):
        core_graph.velocity_limits(stage, "/World/missing")


@pytest.fixture
def wheel_stage(nested_articulation_stage):
    from pxr import Sdf, UsdGeom

    stage, physics = nested_articulation_stage
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    for name in reversed(WHEELS):
        joint = physics.RevoluteJoint.Define(stage, f"{JOINT_SCOPE}/{name}")
        drive = physics.DriveAPI.Apply(joint.GetPrim(), "angular")
        drive.CreateStiffnessAttr(0.0)
        drive.CreateDampingAttr(10.0)
    physics.RevoluteJoint.Define(stage, f"{JOINT_SCOPE}/caster")
    physics.FixedJoint.Define(stage, f"{JOINT_SCOPE}/fixed")
    left = stage.GetPrimAtPath(f"{JOINT_SCOPE}/{WHEELS[0]}")
    left.CreateAttribute("physxJoint:maxJointVelocity", Sdf.ValueTypeNames.Float).Set(719.635)
    return stage


def test_setup_core_io_rejects_invalid_config_before_accessing_graph():
    class UntouchedOg:
        def __getattr__(self, name):
            pytest.fail(f"Graph API accessed before config validation: {name}")

    with pytest.raises(ValueError, match="rate"):
        core_graph.setup_core_io(object(), ROBOT, {"core_io": {"rate": 60}}, og=UntouchedOg())


@pytest.mark.parametrize(
    ("meters_per_unit", "joint_schema", "expect_warning"),
    [(0.01, "PrismaticJoint", True), (1.0, "PrismaticJoint", False), (0.01, "RevoluteJoint", False)],
)
def test_startup_warnings_prismatic_stage_units(
    robot_stage, meters_per_unit, joint_schema, expect_warning,
):
    from pxr import UsdGeom

    stage, physics = robot_stage
    UsdGeom.SetStageMetersPerUnit(stage, meters_per_unit)
    for name in ("z_slider", "a_slider"):
        getattr(physics, joint_schema).Define(stage, f"{ROBOT}/{name}")
    physics.PrismaticJoint.Define(stage, "/World/other/outside_slider")
    original_layer = stage.GetRootLayer().ExportToString()

    warnings = core_graph.startup_warnings(stage, ROBOT, {}, physics_engine=lambda: "physx")

    assert stage.GetRootLayer().ExportToString() == original_layer
    if expect_warning:
        warning, = warnings
        assert "0.01" in warning
        assert warning.index("a_slider") < warning.index("z_slider")
        assert "outside_slider" not in warning
        assert "IsaacArticulationController" in warning
        assert "stage units" in warning
    else:
        assert warnings == ()


@pytest.mark.parametrize(
    ("engine", "limit", "expect_warning"),
    [
        ("newton", 90.0, True),
        ("physx", 90.0, False),
        (None, 90.0, False),
        ("newton", None, False),
        ("newton", math.inf, False),
    ],
)
def test_startup_warnings_newton_authored_velocity_limits(robot_stage, engine, limit, expect_warning):
    from pxr import Sdf

    stage, physics = robot_stage
    for name in ("z_wheel", "a_wheel"):
        prim = physics.RevoluteJoint.Define(stage, f"{ROBOT}/{name}").GetPrim()
        attr = prim.CreateAttribute("physxJoint:maxJointVelocity", Sdf.ValueTypeNames.Float)
        if limit is not None:
            attr.Set(limit)

    warnings = core_graph.startup_warnings(stage, ROBOT, {}, physics_engine=lambda: engine)

    if expect_warning:
        warning, = warnings
        assert "Newton" in warning and "maxJointVelocity" in warning
        assert warning.index("a_wheel") < warning.index("z_wheel")
    else:
        assert warnings == ()


def test_resolve_physics_engine_warns_when_getter_fails(caplog):
    def unavailable_engine():
        raise RuntimeError("boom")

    with caplog.at_level(logging.WARNING, logger=LOGGER):
        engine = core_graph._resolve_physics_engine(unavailable_engine)

    assert engine is None
    warning, = [
        record for record in caplog.records
        if record.name == LOGGER and record.levelno == logging.WARNING
    ]
    assert "boom" in warning.getMessage()
    assert "Newton tensor backend" in warning.getMessage()


def test_resolve_physics_engine_returns_engine_without_warning(caplog):
    with caplog.at_level(logging.WARNING, logger=LOGGER):
        engine = core_graph._resolve_physics_engine(lambda: "newton")

    assert engine == "newton"
    assert not any(
        record.name == LOGGER and record.levelno == logging.WARNING for record in caplog.records
    )


@pytest.mark.parametrize("use_default", [False, True], ids=["injected", "default"])
def test_startup_warnings_handles_failing_engine_getter(
    wheel_stage, monkeypatch, caplog, use_default,
):
    def unavailable_engine():
        raise RuntimeError("Engine unavailable")

    if use_default:
        manager_module = ModuleType("isaacsim.core.simulation_manager")

        class SimulationManager:
            get_active_physics_engine = staticmethod(unavailable_engine)

        manager_module.SimulationManager = SimulationManager
        monkeypatch.setitem(sys.modules, manager_module.__name__, manager_module)

    with caplog.at_level(logging.WARNING, logger=LOGGER):
        warnings = core_graph.startup_warnings(
            wheel_stage, ROBOT, {}, physics_engine=None if use_default else unavailable_engine,
        )

    assert warnings == ()
    warning, = [
        record for record in caplog.records
        if record.name == LOGGER and record.levelno == logging.WARNING
    ]
    assert "Engine unavailable" in warning.getMessage()
    assert "Newton tensor backend" in warning.getMessage()


@pytest.mark.parametrize("mode", [JointMode.PASSIVE, JointMode.VELOCITY])
def test_startup_warnings_passive_joints(robot_stage, mode):
    stage, physics = robot_stage
    for name in ("z_caster", "a_caster", "driven_wheel"):
        prim = physics.RevoluteJoint.Define(stage, f"{ROBOT}/{name}").GetPrim()
        if name == "driven_wheel" or mode is JointMode.VELOCITY:
            physics.DriveAPI.Apply(prim, "angular").CreateDampingAttr(10.0)
    modes = {"z_caster": mode, "a_caster": mode, "driven_wheel": JointMode.VELOCITY}

    warnings = core_graph.startup_warnings(stage, ROBOT, modes, physics_engine=lambda: None)

    if mode is JointMode.PASSIVE:
        warning, = warnings
        assert warning.index("a_caster") < warning.index("z_caster")
        assert "driven_wheel" not in warning
        assert "not respond" in warning and "/joint_command" in warning
    else:
        assert warnings == ()


def test_startup_warnings_order(wheel_stage):
    from pxr import UsdGeom, UsdPhysics

    UsdGeom.SetStageMetersPerUnit(wheel_stage, 0.01)
    UsdPhysics.PrismaticJoint.Define(wheel_stage, f"{JOINT_SCOPE}/slider")

    warnings = core_graph.startup_warnings(
        wheel_stage, ROBOT, MODES, physics_engine=lambda: "newton",
    )

    assert isinstance(warnings, tuple)
    prismatic, newton, passive = warnings
    assert "slider" in prismatic and "stage units" in prismatic
    assert "Newton" in newton and WHEELS[0] in newton
    assert "caster" in passive and "/joint_command" in passive


@pytest.mark.parametrize(
    ("engine", "enabled", "enable_result"),
    [
        ("newton", False, True),
        ("newton", True, True),
        ("physx", False, True),
        (None, False, True),
        ("newton", False, False),
    ],
    ids=["enable-newton", "already-enabled", "physx", "unknown-engine", "enable-failure"],
)
def test_setup_core_io_checks_newton_tensors(wheel_stage, engine, enabled, enable_result):
    og = FakeOg()
    manager = Mock()
    manager.is_extension_enabled.return_value = enabled
    get_extension_manager = Mock(return_value=manager)
    engine_edit_counts = []

    def physics_engine():
        engine_edit_counts.append(len(og.Controller.edit_calls))
        if engine is None:
            raise RuntimeError("Engine unavailable")
        return engine

    def enable_extension(name, enable):
        assert og.Controller.edit_calls == []
        return enable_result

    manager.set_extension_enabled_immediate.side_effect = enable_extension
    kwargs = dict(
        og=og, make_target=lambda path: [path], physics_engine=physics_engine,
        get_extension_manager=get_extension_manager,
    )
    if enable_result:
        core_graph.setup_core_io(wheel_stage, ROBOT, {}, **kwargs)
        assert len(og.Controller.edit_calls) == 1
    else:
        with pytest.raises(
            RuntimeError,
            match=r"^Failed to enable required Newton extension isaacsim\.physics\.newton\.tensors$",
        ):
            core_graph.setup_core_io(wheel_stage, ROBOT, {}, **kwargs)
        assert og.Controller.edit_calls == []

    assert engine_edit_counts == [0]
    if engine == "newton":
        get_extension_manager.assert_called_once_with()
        manager.is_extension_enabled.assert_called_once_with(NEWTON_TENSORS)
    else:
        get_extension_manager.assert_not_called()
        manager.is_extension_enabled.assert_not_called()

    if engine == "newton" and not enabled:
        manager.set_extension_enabled_immediate.assert_called_once_with(NEWTON_TENSORS, True)
    else:
        manager.set_extension_enabled_immediate.assert_not_called()


@pytest.mark.parametrize("use_default", [False, True], ids=["injected", "default"])
def test_setup_core_io_applies_graph_and_logs_warnings(wheel_stage, monkeypatch, caplog, use_default):
    calls = []

    class SimulationManager:
        @staticmethod
        def get_active_physics_engine():
            calls.append("default engine")
            return "newton"

        @staticmethod
        def register_callback(*args, **kwargs):
            pytest.fail("Core I/O registered a simulation callback")

    class SimulationEvent:
        PHYSICS_PRE_STEP = object()

    manager_module = ModuleType("isaacsim.core.simulation_manager")
    manager_module.SimulationManager = SimulationManager
    manager_module.SimulationEvent = SimulationEvent
    monkeypatch.setitem(sys.modules, manager_module.__name__, manager_module)

    def injected_engine():
        calls.append("injected engine")
        return "newton"

    og = FakeOg()
    manager = Mock()
    manager.is_extension_enabled.return_value = True
    get_extension_manager = Mock(return_value=manager)
    logger = logging.getLogger(LOGGER + ".test")
    with caplog.at_level(logging.INFO, logger=logger.name):
        core = core_graph.setup_core_io(
            wheel_stage, ROBOT, {}, og=og, make_target=lambda path: ["T:" + path],
            logger=logger, physics_engine=None if use_default else injected_engine,
            get_extension_manager=get_extension_manager,
        )

    assert calls == (["default engine"] if use_default else ["injected engine"])
    manager.is_extension_enabled.assert_called_once_with(NEWTON_TENSORS)
    assert isinstance(core, core_graph.CoreIo)
    assert {field.name for field in fields(core)} == {"spec", "warnings"}
    assert not hasattr(core, "relay")
    assert not hasattr(core, "subscription")
    assert_wheel_graph(core.spec, *TRIGGERS[0], articulation_root=ARTICULATION_ROOT)
    assert_graph_edit(
        og, core.spec, og.GraphPipelineStage.GRAPH_PIPELINE_STAGE_ONDEMAND,
        ["T:" + ARTICULATION_ROOT],
    )

    assert isinstance(core.warnings, tuple)
    newton, passive = core.warnings
    assert "Newton" in newton and WHEELS[0] in newton
    assert "caster" in passive and "/joint_command" in passive
    records = [record for record in caplog.records if record.name == logger.name]
    assert tuple(
        record.getMessage() for record in records if record.levelno == logging.WARNING
    ) == core.warnings
    info, = (record.getMessage() for record in records if record.levelno == logging.INFO)
    for value in (GRAPH, f"articulation_root={ARTICULATION_ROOT}", "clock",
                  "joint_states", "joint_command", "2"):
        assert value in info


def test_setup_core_io_targets_instanced_articulation(instanced_arm_stage):
    og = FakeOg()

    core = core_graph.setup_core_io(
        instanced_arm_stage, ROBOT, {}, og=og, make_target=lambda path: [path],
        physics_engine=lambda: "physx",
    )

    assert core.spec.command_joints == tuple(sorted(INSTANCED_MODES))
    (_, edits), = og.Controller.edit_calls
    keys = og.Controller.Keys
    assert dict(edits[keys.CREATE_NODES])["articulation"] == NODE_TYPES["articulation"]
    values = dict(edits[keys.SET_VALUES])
    assert values["articulation.inputs:robotPath"] == INSTANCED_ROOT
    assert values["read_joints.inputs:prim"] == [INSTANCED_ROOT]
    assert COMMAND_CONNECTIONS <= set(edits[keys.CONNECT])
    warning, = core.warnings
    assert "0.01" in warning
    assert "stage units" in warning
    assert "slider" in warning


def test_setup_core_io_warns_for_prismatic_joint_in_sibling_scope(nested_articulation_stage):
    from pxr import UsdGeom

    stage, physics = nested_articulation_stage
    UsdGeom.SetStageMetersPerUnit(stage, 0.01)
    slider = physics.PrismaticJoint.Define(stage, f"{JOINT_SCOPE}/slider")
    physics.DriveAPI.Apply(slider.GetPrim(), "linear").CreateStiffnessAttr(10.0)

    core = core_graph.setup_core_io(
        stage, ROBOT, {}, og=FakeOg(), make_target=lambda path: [path],
        physics_engine=lambda: "physx",
    )

    warning, = core.warnings
    assert "0.01" in warning
    assert "slider" in warning
    assert "stage units" in warning
