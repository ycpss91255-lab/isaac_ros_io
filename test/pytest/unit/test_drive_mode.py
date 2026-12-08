"""Test joint mode classification from gains and USD DriveAPI."""

from enum import Enum

import pytest

from isaac_ros_io.drive_mode import JointMode, classify, joint_modes


@pytest.mark.parametrize(
    ("has_drive", "stiffness", "damping", "expected"),
    [
        (True, 100.0, 5.0, JointMode.POSITION),
        (True, 0.0, 5.0, JointMode.VELOCITY),
        (True, 0.0, 0.0, JointMode.EFFORT),
        (False, None, None, JointMode.PASSIVE),
        (False, -1, float("nan"), JointMode.PASSIVE),
        (True, 100.0, 0.0, JointMode.POSITION),
    ],
)
def test_classify(has_drive, stiffness, damping, expected):
    assert classify(has_drive, stiffness, damping) is expected


@pytest.mark.parametrize("field", ["stiffness", "damping"])
@pytest.mark.parametrize(
    "value", [None, -1.0, float("nan"), float("inf"), -float("inf"), "1", True]
)
def test_classify_rejects_invalid_gain(field, value):
    gains = {"stiffness": 100.0, "damping": 5.0}
    gains[field] = value

    with pytest.raises(ValueError) as exc_info:
        classify(True, **gains, joint="wheel_left")

    message = str(exc_info.value)
    assert field in message
    assert repr(value) in message
    assert "wheel_left" in message


def test_joint_mode_members_are_strings():
    assert issubclass(JointMode, str)
    assert issubclass(JointMode, Enum)
    assert {
        name: member.value for name, member in JointMode.__members__.items()
    } == {
        "POSITION": "position",
        "VELOCITY": "velocity",
        "EFFORT": "effort",
        "PASSIVE": "passive",
    }
    for member in JointMode:
        assert isinstance(member, str)
        assert member == member.value


@pytest.fixture
def robot_stage():
    pytest.importorskip("pxr", reason="pxr (OpenUSD) not importable in this interpreter")
    from pxr import Usd, UsdGeom, UsdPhysics

    stage = Usd.Stage.CreateInMemory()
    robot = UsdGeom.Xform.Define(stage, "/World/robot")
    UsdPhysics.ArticulationRootAPI.Apply(robot.GetPrim())
    UsdGeom.Scope.Define(stage, "/World/robot/joints")
    return stage, UsdPhysics


def test_joint_modes_reads_matching_drives_under_articulation(robot_stage):
    stage, physics = robot_stage
    joint_definitions = [
        (physics.RevoluteJoint, "rev_pos", "angular", 100.0, 10.0),
        (physics.RevoluteJoint, "rev_vel", "angular", 0.0, 5.0),
        (physics.PrismaticJoint, "pri_eff", "linear", 0.0, 0.0),
        (physics.RevoluteJoint, "rev_none", None, None, None),
        (physics.PrismaticJoint, "pri_pos", "linear", 50.0, None),
        (physics.RevoluteJoint, "rev_wrong_instance", "linear", 100.0, 10.0),
        (physics.FixedJoint, "fixed", None, None, None),
    ]
    for joint_type, name, instance, stiffness, damping in joint_definitions:
        joint = joint_type.Define(stage, f"/World/robot/joints/{name}")
        if instance is not None:
            drive = physics.DriveAPI.Apply(joint.GetPrim(), instance)
            drive.CreateStiffnessAttr(stiffness)
            if damping is not None:
                drive.CreateDampingAttr(damping)

    physics.RevoluteJoint.Define(stage, "/World/other/rev_out")

    assert joint_modes(stage, "/World/robot") == {
        "rev_pos": JointMode.POSITION,
        "rev_vel": JointMode.VELOCITY,
        "pri_eff": JointMode.EFFORT,
        "rev_none": JointMode.PASSIVE,
        "pri_pos": JointMode.POSITION,
        "rev_wrong_instance": JointMode.PASSIVE,
    }


def test_joint_modes_rejects_missing_articulation_root(robot_stage):
    stage, _ = robot_stage

    with pytest.raises(ValueError):
        joint_modes(stage, "/World/missing")


def test_joint_modes_reports_joint_with_negative_stiffness(robot_stage):
    stage, physics = robot_stage
    joint = physics.RevoluteJoint.Define(stage, "/World/robot/joints/rev_invalid")
    drive = physics.DriveAPI.Apply(joint.GetPrim(), "angular")
    drive.CreateStiffnessAttr(-1.0)
    drive.CreateDampingAttr(0.0)

    with pytest.raises(ValueError, match="rev_invalid"):
        joint_modes(stage, "/World/robot")
