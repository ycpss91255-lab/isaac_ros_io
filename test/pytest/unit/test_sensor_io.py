"""Test sensor I/O configuration and setup without simulator dependencies."""

import logging
import os
import re
import subprocess
import sys
from dataclasses import FrozenInstanceError, replace
from pathlib import Path
from types import MappingProxyType, ModuleType
from unittest.mock import Mock

import pytest

from isaac_ros_io.sensors import SensorKind, SensorPrim, build_specs
from test_sensors import ROBOT, FakeOg, robot_stage


@pytest.fixture
def sensor_io():
    from isaac_ros_io import sensor_io

    return sensor_io


@pytest.fixture
def found():
    return [
        SensorPrim("/World/robot/rgb", "rgb", SensorKind.CAMERA, width=640, height=480),
        SensorPrim("/World/robot/imu", "imu", SensorKind.IMU),
        SensorPrim("/World/robot/scan", "scan", SensorKind.LIDAR_2D),
    ]


@pytest.mark.parametrize("config", [{}, {"sensors": None}, {"sensors": {}}])
def test_parse_sensor_config_defaults(sensor_io, config):
    cfg = sensor_io.parse_sensor_config(config)

    assert isinstance(cfg, sensor_io.SensorIoConfig)
    assert cfg == sensor_io.SensorIoConfig()
    assert cfg.enabled is True
    assert cfg.namespace == ""
    assert dict(cfg.topics) == {}
    assert cfg.graph_root == "/World/isaac_ros_io/sensors"
    assert cfg.default_width == 1280
    assert dict(cfg.rates) == {}
    assert cfg.render_hz is None
    assert cfg.physics_hz is None


def test_parse_sensor_config_accepts_read_only_overrides(sensor_io):
    topics = {"rgb": "/front/rgb/image", "_imu2": "/imu_2"}
    config = MappingProxyType({
        "sensors": MappingProxyType({
            "enabled": False,
            "namespace": "/fleet//robot_2/",
            "topics": MappingProxyType(topics),
            "graph_root": "/World/Robot/SensorGraphs",
            "default_width": 640,
        }),
    })

    cfg = sensor_io.parse_sensor_config(config)

    assert cfg.enabled is False
    assert cfg.namespace == "/fleet//robot_2/"
    assert dict(cfg.topics) == topics
    assert cfg.graph_root == "/World/Robot/SensorGraphs"
    assert cfg.default_width == 640


def test_parse_sensor_config_accepts_and_copies_rates(sensor_io):
    rates = {"camera": 30, "depth_camera": 29.4, "imu": 200, "_front2": 25}
    cfg = sensor_io.parse_sensor_config({"sensors": {
        "rates": MappingProxyType(rates), "render_hz": 58.8, "physics_hz": 200,
    }})

    rates["camera"] = 10
    assert isinstance(cfg.rates, MappingProxyType)
    assert dict(cfg.rates) == {"camera": 30, "depth_camera": 29.4, "imu": 200, "_front2": 25}
    assert cfg.render_hz == 58.8
    assert cfg.physics_hz == 200


@pytest.mark.parametrize("field", ["rates", "render_hz", "physics_hz"])
@pytest.mark.parametrize(
    "invalid_hz", [True, False, float("nan"), float("inf"), -float("inf"), 0, -1, "30"],
    ids=["true", "false", "nan", "positive-inf", "negative-inf", "zero", "negative", "string"],
)
def test_parse_sensor_config_rejects_invalid_hz(sensor_io, field, invalid_hz):
    valid = {"rgb": 30} if field == "rates" else 30
    invalid = {"rgb": invalid_hz} if field == "rates" else invalid_hz
    sensor_io.parse_sensor_config({"sensors": {field: valid}})

    with pytest.raises(ValueError):
        sensor_io.parse_sensor_config({"sensors": {field: invalid}})


@pytest.mark.parametrize("rates", [[], "rgb", {1: 30}, {"front/rgb": 30}, {"rgb": None}])
def test_parse_sensor_config_rejects_invalid_rate_mapping(sensor_io, rates):
    sensor_io.parse_sensor_config({"sensors": {"rates": {"rgb": 30}}})

    with pytest.raises((TypeError, ValueError)):
        sensor_io.parse_sensor_config({"sensors": {"rates": rates}})


@pytest.mark.parametrize("key", ["lidar_2d", "lidar_3d"])
def test_parse_sensor_config_rejects_lidar_kind_rate(sensor_io, key):
    with pytest.raises(ValueError, match=r"(?i)RTX.*LiDAR.*rate"):
        sensor_io.parse_sensor_config({"sensors": {"rates": {key: 10}}})


@pytest.mark.parametrize("value", [[], "rgb", False])
def test_parse_sensor_config_rejects_non_mapping(sensor_io, value):
    with pytest.raises(TypeError, match=re.escape("sensors")):
        sensor_io.parse_sensor_config({"sensors": value})


def test_parse_sensor_config_names_unknown_key(sensor_io):
    with pytest.raises(ValueError, match=re.escape("unexpected")):
        sensor_io.parse_sensor_config({"sensors": {"unexpected": True}})


@pytest.mark.parametrize(
    ("key", "value"),
    [
        ("enabled", 1),
        ("enabled", "false"),
        ("namespace", 1),
        ("namespace", "fleet/robot-2"),
        ("namespace", "fleet/2robot"),
        ("graph_root", "World/SensorGraphs"),
        ("graph_root", "/World/Robot.property"),
        ("graph_root", 123),
        ("default_width", 0),
        ("default_width", -1),
        ("default_width", 640.0),
        ("default_width", True),
    ],
)
def test_parse_sensor_config_rejects_invalid_fields(sensor_io, key, value):
    with pytest.raises(ValueError):
        sensor_io.parse_sensor_config({"sensors": {key: value}})


@pytest.mark.parametrize("topics", [[], "rgb", None])
def test_parse_sensor_config_rejects_non_mapping_topics(sensor_io, topics):
    with pytest.raises((TypeError, ValueError)):
        sensor_io.parse_sensor_config({"sensors": {"topics": topics}})


@pytest.mark.parametrize("name", [1, "", "front/rgb", "2imu"])
def test_parse_sensor_config_rejects_invalid_sensor_names(sensor_io, name):
    with pytest.raises((TypeError, ValueError)):
        sensor_io.parse_sensor_config({"sensors": {"topics": {name: "/image"}}})


@pytest.mark.parametrize("topic", ["image", "/", "/rgb//image", "/rgb/", "/2image", "/café", 123])
def test_parse_sensor_config_names_sensor_with_invalid_topic(sensor_io, topic):
    with pytest.raises(ValueError, match=re.escape("front_camera")):
        sensor_io.parse_sensor_config({"sensors": {"topics": {"front_camera": topic}}})


def test_sensor_io_config_is_frozen(sensor_io):
    cfg = sensor_io.SensorIoConfig()

    with pytest.raises(FrozenInstanceError):
        cfg.enabled = False


@pytest.mark.parametrize(
    ("image_topic", "info_topic"),
    [("/front/rgb/image", "/front/rgb/camera_info"), ("/image", "/camera_info")],
)
def test_apply_topic_overrides_preserves_order_and_derives_camera_info(
    sensor_io, found, image_topic, info_topic
):
    original = build_specs(found)
    camera, imu, scan = original

    result = sensor_io.apply_topic_overrides(original, {"imu": "/robot/imu", "rgb": image_topic})

    assert result == [
        replace(camera, topic=image_topic, info_topic=info_topic),
        replace(imu, topic="/robot/imu"),
        scan,
    ]


def test_apply_topic_overrides_rejects_unknown_sensor(sensor_io, found):
    with pytest.raises(ValueError, match=re.escape("missing_sensor")):
        sensor_io.apply_topic_overrides(build_specs(found), {"missing_sensor": "/image"})


@pytest.mark.parametrize(
    ("topics", "duplicate"),
    [
        ({"imu": "/scan/scan"}, "/scan/scan"),
        ({"imu": "/rgb/camera_info"}, "/rgb/camera_info"),
        ({"rgb": "/front/image", "imu": "/front/camera_info"}, "/front/camera_info"),
        ({"rgb": "/front/camera_info"}, "/front/camera_info"),
    ],
)
def test_apply_topic_overrides_rejects_duplicate_topics(sensor_io, found, topics, duplicate):
    with pytest.raises(ValueError, match=re.escape(duplicate)):
        sensor_io.apply_topic_overrides(build_specs(found), topics)


@pytest.mark.parametrize(
    ("topics", "reserved_topic", "sensor_name"),
    [
        ({"imu": "/joint_states"}, "/joint_states", "imu"),
        ({"rgb": "/front/image"}, "/front/camera_info", "rgb"),
        ({}, "/imu/data", "imu"),
    ],
    ids=["data_override", "derived_camera_info", "default_data_topic"],
)
def test_apply_topic_overrides_rejects_reserved_topics(
    sensor_io, found, topics, reserved_topic, sensor_name
):
    specs = build_specs(found)
    prim_path = next(spec.prim_path for spec in specs if spec.name == sensor_name)

    with pytest.raises(ValueError, match=r"(?i)\bcore I/O topic\b") as exc_info:
        sensor_io.apply_topic_overrides(specs, topics, reserved_topics=(reserved_topic,))

    assert reserved_topic in str(exc_info.value)
    assert prim_path in str(exc_info.value)


def test_apply_topic_overrides_accepts_noncolliding_reserved_topics(sensor_io, found):
    specs = build_specs(found)
    topics = {"rgb": "/front/image"}
    expected = sensor_io.apply_topic_overrides(specs, topics)

    assert sensor_io.apply_topic_overrides(
        specs, topics, reserved_topics=("/clock", "/joint_states", "/joint_command")
    ) == expected


def test_setup_sensor_io_rejects_reserved_topic_before_applying(sensor_io, found, monkeypatch):
    def apply(*args, **kwargs):
        pytest.fail("A reserved topic collision must prevent applying sensor specs")

    monkeypatch.setattr(sensor_io.sensors, "discover_sensors", lambda *args, **kwargs: found)
    monkeypatch.setattr(sensor_io.sensors, "apply_specs", apply)
    cfg = sensor_io.parse_sensor_config({"sensors": {"topics": {"imu": "/joint_states"}}})

    with pytest.raises(ValueError, match=re.escape("/joint_states")):
        sensor_io.setup_sensor_io(
            object(), "/World/robot", cfg, og=object(), reserved_topics=("/joint_states",)
        )


def test_setup_sensor_io_disabled_skips_discovery(sensor_io, monkeypatch, caplog):
    def discover(*args, **kwargs):
        pytest.fail("Disabled sensors must skip discovery")

    monkeypatch.setattr(sensor_io.sensors, "discover_sensors", discover)
    cfg = sensor_io.SensorIoConfig(enabled=False, render_hz=60, physics_hz=200)

    with caplog.at_level(logging.INFO, logger="isaac_ros_io.sensor_io"):
        assert sensor_io.setup_sensor_io(object(), "/World/robot", cfg) == []

    assert any(
        record.levelno == logging.INFO and "disabled" in record.getMessage().lower()
        for record in caplog.records
    )
    assert not sensor_io_warnings(caplog)


@pytest.mark.parametrize("topics", [{}, {"missing_sensor": "/image"}])
def test_setup_sensor_io_logs_empty_discovery_without_applying(
    sensor_io, monkeypatch, caplog, topics
):
    calls = []
    monkeypatch.setattr(sensor_io.sensors, "discover_sensors", lambda *args, **kwargs: [])
    monkeypatch.setattr(sensor_io.sensors, "apply_specs", lambda *args, **kwargs: calls.append(args))
    cfg = sensor_io.parse_sensor_config({"sensors": {"topics": topics}})
    robot_prim = "/World/robot"

    with caplog.at_level(logging.INFO):
        assert sensor_io.setup_sensor_io(object(), robot_prim, cfg, og=None) == []

    assert calls == []
    assert any(
        record.levelno == logging.INFO
        and "no sensors found" in record.getMessage().lower()
        and robot_prim in record.getMessage()
        for record in caplog.records
    )
    assert all(record.levelno < logging.ERROR for record in caplog.records)


def test_setup_sensor_io_applies_overrides_and_uses_supplied_logger(
    sensor_io, found, monkeypatch, caplog
):
    calls = []
    stage = object()
    robot_prim = "/World/robot"
    og = object()
    logger = logging.getLogger("test_sensor_io.custom")
    cfg = sensor_io.parse_sensor_config({"sensors": {
        "default_width": 640,
        "namespace": "fleet/robot",
        "graph_root": "/World/SensorGraphs",
        "topics": {"rgb": "/front/rgb/image"},
    }})

    def discover(stage, robot_prim, *, default_width):
        calls.append(("discover", stage, robot_prim, default_width))
        return found

    def build(sensors, *, namespace):
        calls.append(("build", sensors, namespace))
        return build_specs(sensors, namespace=namespace)

    def apply(specs, og, *, graph_root):
        calls.append(("apply", list(specs), og, graph_root))

    monkeypatch.setattr(sensor_io.sensors, "discover_sensors", discover)
    monkeypatch.setattr(sensor_io.sensors, "build_specs", build)
    monkeypatch.setattr(sensor_io.sensors, "apply_specs", apply)

    with caplog.at_level(logging.INFO, logger=logger.name):
        result = sensor_io.setup_sensor_io(stage, robot_prim, cfg, og=og, logger=logger)

    camera, imu, scan = build_specs(found, namespace="fleet/robot")
    expected = [
        replace(camera, topic="/front/rgb/image", info_topic="/front/rgb/camera_info"),
        imu,
        scan,
    ]
    assert result == expected
    assert calls == [
        ("discover", stage, robot_prim, 640),
        ("build", found, "fleet/robot"),
        ("apply", expected, og, "/World/SensorGraphs"),
    ]
    messages = "\n".join(
        record.getMessage() for record in caplog.records
        if record.name == logger.name and record.levelno == logging.INFO
    )
    assert re.search(rf"\b{len(expected)}\b", messages)
    for spec in expected:
        assert spec.topic in messages
        if spec.info_topic is not None:
            assert spec.info_topic in messages


@pytest.fixture
def rate_stage():
    pytest.importorskip("pxr", reason="pxr (OpenUSD) not importable in this interpreter")
    from pxr import Usd, UsdGeom

    stage = Usd.Stage.CreateInMemory()
    UsdGeom.Xform.Define(stage, ROBOT)
    return stage


def define_scan(stage, name):
    from pxr import Sdf

    lidar = stage.DefinePrim(f"{ROBOT}/{name}", "OmniLidar")
    lidar.SetMetadata(
        "apiSchemas", Sdf.TokenListOp.CreateExplicit(["OmniSensorGenericLidarCoreAPI"])
    )
    lidar.CreateAttribute("omni:sensor:Core:scanRateBaseHz", Sdf.ValueTypeNames.UInt).Set(10)
    lidar.CreateAttribute(
        "omni:sensor:Core:emitterState:s001:elevationDeg", Sdf.ValueTypeNames.FloatArray
    ).Set([0.0])


def test_setup_sensor_io_camera_kind_rate_ignores_lidar_named_camera(sensor_io, rate_stage):
    from pxr import UsdGeom

    define_scan(rate_stage, "camera")
    UsdGeom.Camera.Define(rate_stage, f"{ROBOT}/front")
    config = sensor_io.SensorIoConfig(rates={"camera": 30}, render_hz=60, physics_hz=200)

    specs = {
        spec.name: spec
        for spec in sensor_io.setup_sensor_io(rate_stage, ROBOT, config, og=FakeOg())
    }

    assert specs["front"].publish_hz == 30
    lidar = specs["camera"]
    assert lidar.kind == SensorKind.LIDAR_2D
    assert (lidar.publish_hz, lidar.trigger, lidar.step) == (None, "playback_tick", 1)


def test_setup_sensor_io_imu_kind_rate_ignores_camera_named_imu(sensor_io, rate_stage):
    from pxr import UsdGeom

    UsdGeom.Camera.Define(rate_stage, f"{ROBOT}/imu")
    rate_stage.DefinePrim(f"{ROBOT}/imu_link", "IsaacImuSensor")
    config = sensor_io.SensorIoConfig(rates={"imu": 100}, render_hz=60, physics_hz=200)

    specs = {
        spec.name: spec
        for spec in sensor_io.setup_sensor_io(rate_stage, ROBOT, config, og=FakeOg())
    }

    assert specs["imu_link"].publish_hz == 100
    assert specs["imu"].publish_hz is None


def test_setup_sensor_io_name_rate_takes_precedence_over_kind_rate(sensor_io, rate_stage):
    from pxr import UsdGeom

    UsdGeom.Camera.Define(rate_stage, f"{ROBOT}/front")
    UsdGeom.Camera.Define(rate_stage, f"{ROBOT}/rear")
    config = sensor_io.SensorIoConfig(
        rates={"camera": 15, "front": 30}, render_hz=60, physics_hz=200
    )

    specs = sensor_io.setup_sensor_io(rate_stage, ROBOT, config, og=FakeOg())

    assert {spec.name: spec.publish_hz for spec in specs} == {"front": 30, "rear": 15}


@pytest.mark.parametrize(
    ("key", "message"),
    [
        ("missing_sensor", "Rate override for unknown sensor 'missing_sensor'"),
        ("scan", "The RTX LiDAR owns its publish rate"),
    ],
)
def test_setup_sensor_io_rejects_invalid_rate_overrides(
    sensor_io, rate_stage, monkeypatch, key, message
):
    def apply(*args, **kwargs):
        pytest.fail("An invalid rate override must prevent applying sensor specs")

    define_scan(rate_stage, "scan")
    monkeypatch.setattr(sensor_io.sensors, "apply_specs", apply)
    cfg = sensor_io.parse_sensor_config({"sensors": {
        "rates": {key: 10}, "render_hz": 60, "physics_hz": 200,
    }})

    with pytest.raises(ValueError, match=message):
        sensor_io.setup_sensor_io(rate_stage, ROBOT, cfg, og=FakeOg())


@pytest.fixture
def applied_rate_specs(sensor_io, found, monkeypatch):
    applied = []
    monkeypatch.setattr(sensor_io.sensors, "discover_sensors", lambda *args, **kwargs: found)
    monkeypatch.setattr(
        sensor_io.sensors, "apply_specs", lambda specs, *args, **kwargs: applied.extend(specs)
    )
    return applied


def test_setup_sensor_io_resolves_rates_and_logs_plan(
    sensor_io, found, applied_rate_specs, caplog
):
    physics_engine = Mock(side_effect=unexpected_rate_query)
    found[1] = replace(found[1], name="body_imu", path="/World/robot/body_imu")
    cfg = sensor_io.parse_sensor_config({"sensors": {
        "rates": {"camera": 15, "rgb": 23, "imu": 100},
    }})
    queries = []

    def render_hz():
        queries.append("render")
        return 72

    def physics_hz():
        queries.append("physics")
        return 300

    logger = logging.getLogger("test_sensor_io.rate_plan")
    with caplog.at_level(logging.INFO, logger=logger.name):
        result = sensor_io.setup_sensor_io(
            object(), "/World/robot", cfg, og=object(), logger=logger,
            render_hz=render_hz, physics_hz=physics_hz,
            physics_engine=physics_engine,
        )

    camera, imu, scan = build_specs(found)
    physics_engine.assert_not_called()
    assert result == applied_rate_specs == [
        replace(camera, trigger="playback_tick", step=3, publish_hz=23),
        replace(imu, trigger="physics_step", step=3, publish_hz=100),
        scan,
    ]
    assert sorted(queries) == ["physics", "render"]
    info_messages = "\n".join(
        record.getMessage() for record in caplog.records
        if record.name == logger.name and record.levelno == logging.INFO
    )
    assert "playback_tick" in info_messages
    assert "physics_step" in info_messages


def unexpected_rate_query():
    pytest.fail("The rate provider should not be queried")


def sensor_io_warnings(caplog):
    return [
        record.getMessage() for record in caplog.records
        if record.name == "isaac_ros_io.sensor_io" and record.levelno == logging.WARNING
    ]


@pytest.mark.parametrize(
    "overrides",
    [{"render_hz": 60}, {"physics_hz": 200}, {"render_hz": 60, "physics_hz": 200}],
    ids=["render", "physics", "both"],
)
@pytest.mark.parametrize("empty_stage", [False, True], ids=["with-sensors", "empty-stage"])
def test_setup_sensor_io_warns_about_source_overrides_without_rates(
    sensor_io, robot_stage, monkeypatch, caplog, overrides, empty_stage
):
    from pxr import Usd

    stage = robot_stage
    if empty_stage:
        stage = Usd.Stage.CreateInMemory()
        stage.DefinePrim(ROBOT, "Xform")
    discover = sensor_io.sensors.discover_sensors
    expected = build_specs(discover(stage, ROBOT))
    warnings_before_discovery = []

    def capture_discovery(*args, **kwargs):
        warnings_before_discovery.extend(sensor_io_warnings(caplog))
        return discover(*args, **kwargs)

    monkeypatch.setattr(sensor_io.sensors, "discover_sensors", capture_discovery)
    config = sensor_io.SensorIoConfig(**overrides)
    with caplog.at_level(logging.WARNING, logger="isaac_ros_io.sensor_io"):
        result = sensor_io.setup_sensor_io(stage, ROBOT, config, og=FakeOg())

    assert result == expected
    (warning,) = sensor_io_warnings(caplog)
    assert warnings_before_discovery == [warning]
    assert "sensors.rates" in warning
    for key in ("render_hz", "physics_hz"):
        assert (f"sensors.{key}" in warning) == (key in overrides)


def test_setup_sensor_io_with_rates_does_not_warn_about_source_overrides(
    sensor_io, applied_rate_specs, caplog
):
    config = sensor_io.SensorIoConfig(rates={"rgb": 30}, render_hz=60, physics_hz=200)

    with caplog.at_level(logging.WARNING, logger="isaac_ros_io.sensor_io"):
        sensor_io.setup_sensor_io(object(), "/World/robot", config, og=object())

    assert not sensor_io_warnings(caplog)


def test_setup_sensor_io_uses_configured_rates_and_logs_planning_warning(
    sensor_io, applied_rate_specs, caplog
):
    physics_engine = Mock(side_effect=unexpected_rate_query)
    cfg = sensor_io.parse_sensor_config({"sensors": {
        "rates": {"camera": 24}, "render_hz": 60, "physics_hz": 200,
    }})

    result = sensor_io.setup_sensor_io(
        object(), "/World/robot", cfg, og=object(),
        render_hz=unexpected_rate_query, physics_hz=unexpected_rate_query,
        physics_engine=physics_engine,
    )

    physics_engine.assert_not_called()
    assert result == applied_rate_specs
    assert (result[0].trigger, result[0].step, result[0].publish_hz) == ("playback_tick", 3, 24)
    warnings = [
        record.getMessage().lower() for record in caplog.records
        if record.levelno == logging.WARNING
    ]
    assert len(warnings) == 1
    assert all(detail in warnings[0] for detail in ("camera", "24", "20", "hz"))


@pytest.mark.parametrize("source", ["render", "physics"])
@pytest.mark.parametrize("failure", [ImportError, RuntimeError, 0, -10], ids=[
    "import-error", "runtime-error", "zero", "negative",
])
def test_setup_sensor_io_warns_and_falls_back_to_60_hz(
    sensor_io, applied_rate_specs, caplog, source, failure
):
    def unavailable_hz():
        if isinstance(failure, type):
            raise failure("Live rate unavailable")
        return failure

    if source == "render":
        settings = {"rates": {"camera": 30}, "physics_hz": 200}
        target, expected_trigger, expected_step = 0, "playback_tick", 2
    else:
        settings = {"rates": {"imu": 30}, "render_hz": 20}
        target, expected_trigger, expected_step = 1, "physics_step", 2
    cfg = sensor_io.parse_sensor_config({"sensors": settings})
    providers = {"render_hz": unexpected_rate_query, "physics_hz": unexpected_rate_query}
    providers[f"{source}_hz"] = unavailable_hz

    result = sensor_io.setup_sensor_io(object(), "/World/robot", cfg, og=object(), **providers)

    assert result == applied_rate_specs
    spec = result[target]
    assert (spec.trigger, spec.step, spec.publish_hz) == (expected_trigger, expected_step, 30)
    assert any(
        record.levelno == logging.WARNING
        and re.search(r"\b60(?:\.0+)?\s*hz\b", record.getMessage(), re.I)
        and source in record.getMessage().lower()
        for record in caplog.records
    )


@pytest.fixture
def imu_stage():
    pytest.importorskip("pxr", reason="pxr (OpenUSD) not importable in this interpreter")
    from pxr import Usd

    stage = Usd.Stage.CreateInMemory()
    stage.DefinePrim("/World/robot/imu", "IsaacImuSensor")
    return stage


def test_setup_sensor_io_uses_physics_for_imu_below_render_rate(sensor_io, imu_stage):
    config = sensor_io.SensorIoConfig(rates={"imu": 50})

    (spec,) = sensor_io.setup_sensor_io(
        imu_stage, "/World/robot", config, og=FakeOg(),
        render_hz=lambda: 60, physics_hz=lambda: 200,
    )

    assert (spec.trigger, spec.step) == ("physics_step", 4)


def define_physics_scene(stage, path="/World/physics", *, schemas=(), physx=None, newton=None):
    from pxr import Sdf, UsdPhysics

    prim = UsdPhysics.Scene.Define(stage, path).GetPrim()
    for schema in schemas:
        prim.AddAppliedSchema(schema)
    if physx is not None:
        prim.CreateAttribute("physxScene:timeStepsPerSecond", Sdf.ValueTypeNames.UInt).Set(physx)
    if newton is not None:
        prim.CreateAttribute("newton:timeStepsPerSecond", Sdf.ValueTypeNames.Int).Set(newton)


@pytest.mark.parametrize(
    ("engine", "schemas", "physx", "newton", "expected"),
    [
        pytest.param("newton", ("PhysxSceneAPI",), 60, 1000, 1000.0, id="overlay-newton"),
        pytest.param("physx", ("PhysxSceneAPI",), 60, 1000, 60.0, id="overlay-physx"),
        pytest.param("newton", (), 200, None, 200.0, id="newton-physx-fallback"),
        pytest.param(None, ("NewtonSceneAPI",), None, 120, 120.0, id="infer-newton-api"),
        pytest.param(None, ("PhysxSceneAPI",), 200, None, 200.0, id="infer-physx-api"),
        pytest.param("other", ("PhysxSceneAPI",), 200, 120, 200.0, id="infer-physx-precedence"),
        pytest.param(None, (), None, 120, 120.0, id="infer-newton-attribute"),
    ],
)
def test_stage_physics_hz_reads_scene_rate(
    sensor_io, imu_stage, caplog, engine, schemas, physx, newton, expected
):
    define_physics_scene(imu_stage, schemas=schemas, physx=physx, newton=newton)

    rate = sensor_io.stage_physics_hz(imu_stage, engine=engine)

    assert isinstance(rate, float)
    assert rate == expected
    assert all(record.levelno < logging.WARNING for record in caplog.records)


@pytest.mark.parametrize(
    ("engine", "scene", "expected", "warning_engine"),
    [
        pytest.param(
            "newton", {"schemas": ("NewtonSceneAPI",)}, 1000.0, "newton",
            id="newton-scene",
        ),
        pytest.param("newton", None, 1000.0, "newton", id="missing-newton-scene"),
        pytest.param("physx", {"schemas": ("PhysxSceneAPI",)}, 60.0, "physx", id="physx-scene"),
        pytest.param("physx", {"newton": 120}, 60.0, "physx", id="physx-ignores-newton"),
        pytest.param("physx", None, 60.0, "physx", id="missing-physx-scene"),
        pytest.param(None, {}, 60.0, "unknown", id="bare-scene"),
        pytest.param(
            None, {"schemas": ("NewtonSceneAPI",)}, 1000.0, "newton",
            id="inferred-newton-default",
        ),
        pytest.param(
            None, {"schemas": ("PhysxSceneAPI",), "newton": 120}, 60.0, "physx",
            id="inferred-physx-default",
        ),
    ],
)
def test_stage_physics_hz_warns_when_using_default(
    sensor_io, imu_stage, caplog, engine, scene, expected, warning_engine
):
    if scene is not None:
        define_physics_scene(imu_stage, **scene)
    logger = logging.getLogger("test_sensor_io.physics_default")

    rate = sensor_io.stage_physics_hz(imu_stage, engine=engine, logger=logger)

    assert isinstance(rate, float)
    assert rate == expected
    (warning,) = (record for record in caplog.records if record.levelno >= logging.WARNING)
    assert warning.levelno == logging.WARNING
    assert warning.name == logger.name
    message = warning.getMessage().lower()
    assert warning_engine in message
    assert re.search(rf"\b{int(expected)}(?:\.0+)?\s*hz\b", message)
    assert "sensors.physics_hz" in message


def test_stage_physics_hz_uses_first_scene_in_traversal_order(sensor_io, imu_stage):
    define_physics_scene(imu_stage, "/World/z_first", schemas=("NewtonSceneAPI",), newton=120)
    define_physics_scene(imu_stage, "/World/a_second", schemas=("PhysxSceneAPI",), physx=200)

    assert sensor_io.stage_physics_hz(imu_stage) == 120.0


@pytest.mark.parametrize("invalid_rate", [0, -1, float("nan"), float("inf")])
def test_stage_physics_hz_rejects_invalid_authored_rate(sensor_io, imu_stage, invalid_rate):
    from pxr import Sdf

    define_physics_scene(imu_stage, schemas=("PhysxSceneAPI",), physx=200)
    scene = imu_stage.GetPrimAtPath("/World/physics")
    scene.CreateAttribute("newton:timeStepsPerSecond", Sdf.ValueTypeNames.Double).Set(invalid_rate)

    with pytest.raises(ValueError):
        sensor_io.stage_physics_hz(imu_stage, engine="newton")


@pytest.mark.parametrize(
    ("engine", "scene", "expected"),
    [
        pytest.param(None, None, 60.0, id="missing-unknown-scene"),
        pytest.param(None, {}, 60.0, id="bare-unknown-scene"),
        pytest.param("newton", None, 1000.0, id="missing-newton-scene"),
        pytest.param("newton", {}, 1000.0, id="bare-newton-scene"),
        pytest.param("physx", {"physx": 200}, 200.0, id="authored-physx-scene"),
    ],
)
def test_physics_rate_queries_leave_usd_layers_unchanged(
    sensor_io, imu_stage, engine, scene, expected
):
    if scene is not None:
        define_physics_scene(imu_stage, **scene)
    layers = (imu_stage.GetRootLayer(), imu_stage.GetSessionLayer())
    before = tuple(layer.ExportToString() for layer in layers)

    assert sensor_io.stage_physics_hz(imu_stage, engine=engine) == expected
    assert tuple(layer.ExportToString() for layer in layers) == before

    config = sensor_io.SensorIoConfig(rates={"imu": 30})
    (spec,) = sensor_io.setup_sensor_io(
        imu_stage, "/World/robot", config, og=FakeOg(),
        render_hz=lambda: 20, physics_engine=lambda: engine,
    )

    assert spec.trigger == "physics_step"
    assert tuple(layer.ExportToString() for layer in layers) == before


def test_setup_sensor_io_uses_simulation_manager_engine_for_stage_rate(
    sensor_io, imu_stage, monkeypatch
):
    define_physics_scene(imu_stage, schemas=("PhysxSceneAPI",), physx=60, newton=1000)
    isaacsim = ModuleType("isaacsim")
    core = ModuleType("isaacsim.core")
    manager = ModuleType("isaacsim.core.simulation_manager")
    isaacsim.core = core
    core.simulation_manager = manager
    calls = []

    class SimulationManager:
        @staticmethod
        def get_active_physics_engine():
            calls.append("get_active_physics_engine")
            return "newton"

        @staticmethod
        def get_physics_dt():
            calls.append("get_physics_dt")
            raise AssertionError("Sensor setup must read the stage directly")

    manager.SimulationManager = SimulationManager
    for module in (isaacsim, core, manager):
        monkeypatch.setitem(sys.modules, module.__name__, module)

    config = sensor_io.SensorIoConfig(rates={"imu": 250})
    (spec,) = sensor_io.setup_sensor_io(
        imu_stage, "/World/robot", config, og=FakeOg(), render_hz=lambda: 60
    )

    assert calls == ["get_active_physics_engine"]
    assert (spec.trigger, spec.step, spec.publish_hz) == ("physics_step", 4, 250)


@pytest.mark.parametrize("engine_unavailable", [False, True], ids=["newton", "unknown"])
def test_setup_sensor_io_plans_imu_from_newton_scene(
    sensor_io, imu_stage, caplog, engine_unavailable
):
    define_physics_scene(imu_stage, schemas=("NewtonSceneAPI",), newton=1000)

    physics_engine = Mock(
        return_value="newton",
        side_effect=RuntimeError("Active engine unavailable") if engine_unavailable else None,
    )

    config = sensor_io.SensorIoConfig(rates={"imu": 250})
    (spec,) = sensor_io.setup_sensor_io(
        imu_stage, "/World/robot", config, og=FakeOg(),
        render_hz=lambda: 60, physics_engine=physics_engine,
    )

    physics_engine.assert_called_once_with()
    assert (spec.trigger, spec.step, spec.publish_hz) == ("physics_step", 4, 250)
    assert not sensor_io_warnings(caplog)


def test_setup_sensor_io_warns_and_uses_60_hz_without_scene(sensor_io, imu_stage, caplog):
    config = sensor_io.SensorIoConfig(rates={"imu": 30})

    (spec,) = sensor_io.setup_sensor_io(
        imu_stage, "/World/robot", config, og=FakeOg(),
        render_hz=lambda: 20, physics_engine=lambda: None,
    )

    assert (spec.trigger, spec.step, spec.publish_hz) == ("physics_step", 2, 30)
    (warning,) = sensor_io_warnings(caplog)
    assert re.search(r"\b60(?:\.0+)?\s*hz\b", warning, re.I)
    assert "sensors.physics_hz" in warning


def test_setup_sensor_io_warns_and_uses_60_hz_with_invalid_scene_rate(
    sensor_io, imu_stage, caplog
):
    define_physics_scene(imu_stage, newton=0)
    config = sensor_io.SensorIoConfig(rates={"imu": 30})

    (spec,) = sensor_io.setup_sensor_io(
        imu_stage, "/World/robot", config, og=FakeOg(),
        render_hz=lambda: 20, physics_engine=lambda: "newton",
    )

    assert (spec.trigger, spec.step, spec.publish_hz) == ("physics_step", 2, 30)
    (warning,) = sensor_io_warnings(caplog)
    assert "Could not query physics rate, falling back to 60.0 Hz" in warning


def test_setup_sensor_io_without_rates_skips_rate_providers(
    sensor_io, found, applied_rate_specs, caplog
):
    physics_engine = Mock(side_effect=unexpected_rate_query)
    with caplog.at_level(logging.WARNING, logger="isaac_ros_io.sensor_io"):
        result = sensor_io.setup_sensor_io(
            object(), "/World/robot", sensor_io.SensorIoConfig(), og=object(),
            render_hz=unexpected_rate_query, physics_hz=unexpected_rate_query,
            physics_engine=physics_engine,
        )

    physics_engine.assert_not_called()
    assert result == applied_rate_specs == build_specs(found)
    assert not sensor_io_warnings(caplog)


def test_import_does_not_load_simulator_dependencies():
    repo_root = Path(__file__).resolve().parents[3]
    script = """
import sys

import isaac_ros_io.sensor_io

forbidden = {"omni", "pxr", "isaacsim", "rclpy", "isaac_devkit", "usdrt"}
loaded = {module for module in sys.modules if module.split(".")[0] in forbidden}
assert not loaded, f"Unexpected modules loaded: {sorted(loaded)}"
"""
    result = subprocess.run(
        [sys.executable, "-c", script],
        cwd=repo_root,
        env={**os.environ, "PYTHONPATH": "src"},
        capture_output=True,
        text=True,
    )

    assert result.returncode == 0, result.stderr
