"""Classify USD joint control modes from DriveAPI gains, including instance proxies.

The precedence follows isaacsim.ros2.control 0.1.6, urdf_synth.py:60-81,
and aligns with asset_converter.
"""

from __future__ import annotations

from enum import Enum
from numbers import Real
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from pxr import Sdf, Usd


class JointMode(str, Enum):
    """Control mode for a revolute or prismatic joint."""

    POSITION = "position"
    VELOCITY = "velocity"
    EFFORT = "effort"
    PASSIVE = "passive"


def classify(
    has_drive: bool,
    stiffness: Real | None,
    damping: Real | None,
    *,
    joint: str | None = None,
) -> JointMode:
    """Return the mode from drive presence, stiffness, and damping in that order.

    Without a drive, ignore both gains and return passive. With a drive, both
    gains must be finite, nonnegative real numbers. None and booleans are
    invalid. Raise ValueError with the field, value repr, and joint if supplied.
    """
    if not has_drive:
        return JointMode.PASSIVE

    stiffness_gain = _validate_gain("stiffness", stiffness, joint)
    damping_gain = _validate_gain("damping", damping, joint)
    if stiffness_gain > 0:
        return JointMode.POSITION
    if damping_gain > 0:
        return JointMode.VELOCITY
    return JointMode.EFFORT


def _validate_gain(field: str, value: Real | None, joint: str | None) -> Real:
    if (
        isinstance(value, bool)
        or not isinstance(value, Real)
        or not 0 <= value < float("inf")
    ):
        context = f" for joint {joint!r}" if joint is not None else ""
        raise ValueError(f"Invalid {field}{context}: {value!r}")
    return value


def joint_modes(stage: Usd.Stage, articulation_root_path: str | Sdf.Path) -> dict[str, JointMode]:
    """Return joint modes by prim name for the subtree at the given root.

    Include joints reached through instance proxies.
    Read angular drives on revolute joints and linear drives on prismatic
    joints. Skip fixed and other joint types. Treat unauthored gains as zero.
    Raise ValueError if the root prim is invalid or a drive gain fails the
    validation in classify, with the joint name included for invalid gains.
    """
    from pxr import Sdf, Usd, UsdPhysics

    path = (
        Sdf.Path(articulation_root_path)
        if isinstance(articulation_root_path, str)
        else articulation_root_path
    )
    if not path.IsAbsoluteRootOrPrimPath():
        raise ValueError(f"Invalid articulation root prim: {articulation_root_path!r}")
    root = stage.GetPrimAtPath(path)
    if not root:
        raise ValueError(f"Invalid articulation root prim: {articulation_root_path!r}")

    modes: dict[str, JointMode] = {}
    for prim in Usd.PrimRange(root, Usd.TraverseInstanceProxies()):
        if prim.IsA(UsdPhysics.RevoluteJoint):
            instance = "angular"
        elif prim.IsA(UsdPhysics.PrismaticJoint):
            instance = "linear"
        else:
            continue

        name = prim.GetName()
        drive = UsdPhysics.DriveAPI(prim, instance)
        if not drive:
            modes[name] = JointMode.PASSIVE
            continue

        stiffness = drive.GetStiffnessAttr()
        damping = drive.GetDampingAttr()
        modes[name] = classify(
            True,
            stiffness.Get() if stiffness.HasAuthoredValueOpinion() else 0.0,
            damping.Get() if damping.HasAuthoredValueOpinion() else 0.0,
            joint=name,
        )

    return modes
