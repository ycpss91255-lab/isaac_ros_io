"""Test USD sensor discovery and ROS 2 publisher graph configuration."""

import json
import os
from pathlib import Path
import subprocess
import sys
from dataclasses import replace

import pytest

import isaac_ros_io.sensors as sensors
from isaac_ros_io.sensors import (
    RELIABLE_QOS,
    PublishSpec,
    QosProfile,
    SensorKind,
    SensorPrim,
    apply_specs,
    build_specs,
    discover_sensors,
    graph_edits,
    setup_sensor_publishers,
    topic_names,
)


ROBOT = "/World/robot"
BASE = f"{ROBOT}/base_link"
HEAD = f"{ROBOT}/head_link"
DEPTH_PRODUCT = f"{HEAD}/depth_cam_RenderProduct"

TICK = "omni.graph.action.OnPlaybackTick"
CONTEXT = "isaacsim.ros2.bridge.ROS2Context"
RENDER_PRODUCT = "isaacsim.core.nodes.IsaacCreateRenderProduct"
RUN_ONCE = "isaacsim.core.nodes.OgnIsaacRunOneSimulationFrame"
CAMERA_HELPER = "isaacsim.ros2.bridge.ROS2CameraHelper"
CAMERA_INFO_HELPER = "isaacsim.ros2.bridge.ROS2CameraInfoHelper"
LIDAR_HELPER = "isaacsim.ros2.bridge.ROS2RtxLidarHelper"
READ_SIM_TIME = "isaacsim.core.nodes.IsaacReadSimulationTime"
READ_IMU = "isaacsim.sensors.physics.IsaacReadIMU"
PUBLISH_IMU = "isaacsim.ros2.bridge.ROS2PublishImu"
PHYSICS_STEP = "isaacsim.core.nodes.OnPhysicsStep"
SIMULATION_GATE = "isaacsim.core.nodes.IsaacSimulationGate"


def test_import_does_not_load_simulator_dependencies():
    src = Path(__file__).resolve().parents[3] / "src"
    env = os.environ.copy()
    env["PYTHONPATH"] = os.pathsep.join(
        filter(None, (str(src), env.get("PYTHONPATH")))
    )
    result = subprocess.run(
        [
            sys.executable,
            "-c",
            """
import sys
import isaac_ros_io.sensors

forbidden = {"omni", "pxr", "isaacsim", "rclpy", "isaac_devkit", "asset_converter"}
loaded = forbidden.intersection(name.split(".", 1)[0] for name in sys.modules)
assert not loaded, sorted(loaded)
""",
        ],
        env=env,
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode == 0, result.stdout + result.stderr


def test_qos_profile_json():
    expected = {
        "history": "keepLast",
        "depth": 10,
        "reliability": "reliable",
        "durability": "volatile",
        "deadline": 0.0,
        "lifespan": 0.0,
        "liveliness": "systemDefault",
        "leaseDuration": 0.0,
    }
    assert RELIABLE_QOS == QosProfile()
    assert json.loads(RELIABLE_QOS.to_json()) == expected
    assert RELIABLE_QOS.to_json() == json.dumps(expected, sort_keys=True)

    custom = QosProfile(reliability="bestEffort", depth=5)
    expected.update(reliability="bestEffort", depth=5)
    assert custom.to_json() == json.dumps(expected, sort_keys=True)


@pytest.mark.parametrize("kind", list(SensorKind))
def test_plan_rate_defaults_to_every_playback_tick(kind):
    assert sensors.plan_rate(kind, None, render_hz=60, physics_hz=200) == sensors.RatePlan(
        "playback_tick", 1, None, None
    )


@pytest.mark.parametrize(
    ("kind", "rate", "render", "physics", "trigger", "step", "achieved"),
    [
        (SensorKind.CAMERA, 30, 58.8, 60, "playback_tick", 2, 29.4),
        (SensorKind.CAMERA, 30, 60, 60, "playback_tick", 2, 30),
        (SensorKind.DEPTH_CAMERA, 30, 60, 200, "playback_tick", 2, 30),
        (SensorKind.IMU, 200, 60, 200, "physics_step", 1, 200),
        (SensorKind.IMU, 100, 60, 400, "physics_step", 4, 100),
        (SensorKind.IMU, 50, 60, 200, "physics_step", 4, 50.0),
        (SensorKind.IMU, 40, 60, 200, "physics_step", 5, 40.0),
        (SensorKind.IMU, 30, 60, 60, "playback_tick", 2, 30.0),
        (SensorKind.IMU, 30, 60, 200, "playback_tick", 2, 30.0),
        (SensorKind.IMU, 200, 60, 1000, "physics_step", 5, 200.0),
        (SensorKind.IMU, 20, 60, 200, "playback_tick", 3, 20),
        (SensorKind.IMU, 60, 60, 200, "playback_tick", 1, 60),
        (SensorKind.CAMERA, 100, 105, 200, "playback_tick", 1, 105),
    ],
)
def test_plan_rate_selects_trigger_and_step(kind, rate, render, physics, trigger, step, achieved):
    plan = sensors.plan_rate(kind, rate, render_hz=render, physics_hz=physics)

    assert isinstance(plan, sensors.RatePlan)
    assert (plan.trigger, plan.step) == (trigger, step)
    assert plan.achieved_hz == pytest.approx(achieved)
    assert plan.warning is None


@pytest.mark.parametrize(
    ("kind", "rate", "physics", "trigger", "step", "achieved", "source_limit"),
    [
        (SensorKind.IMU, 200, 60, "playback_tick", 1, 60, "render"),
        (SensorKind.IMU, 100, 30, "playback_tick", 1, 60.0, "render"),
        (SensorKind.CAMERA, 120, 200, "playback_tick", 1, 60, "render"),
        (SensorKind.DEPTH_CAMERA, 62, 200, "playback_tick", 1, 60, "render"),
        (SensorKind.IMU, 200, 195, "physics_step", 1, 195, "physics"),
        (SensorKind.CAMERA, 24, 60, "playback_tick", 3, 20.0, None),
        (SensorKind.IMU, 150, 400, "physics_step", 3, 400 / 3, None),
    ],
)
def test_plan_rate_warns_when_requested_rate_cannot_be_met(
    kind, rate, physics, trigger, step, achieved, source_limit
):
    plan = sensors.plan_rate(kind, rate, render_hz=60, physics_hz=physics)

    assert (plan.trigger, plan.step) == (trigger, step)
    assert plan.achieved_hz == pytest.approx(achieved)
    assert plan.warning
    warning = plan.warning.lower()
    if source_limit is not None:
        assert source_limit in warning
    if abs(achieved - rate) / rate > 0.05:
        assert kind.value in warning
        assert str(rate) in warning
        assert str(int(achieved)) in warning
        assert "hz" in warning


@pytest.mark.parametrize(
    ("kind", "rate", "render", "physics", "trigger", "achieved", "render_limits", "physics_limits"),
    [
        (SensorKind.IMU, 200, 60, 60, "playback_tick", 60, True, True),
        (SensorKind.IMU, 200, 60, 195, "physics_step", 195, True, True),
        (SensorKind.IMU, 100, 80, 150, "playback_tick", 80, True, False),
        (SensorKind.IMU, 100, 190, 99, "physics_step", 99, False, True),
        (SensorKind.CAMERA, 120, 60, 200, "playback_tick", 60, True, False),
        (SensorKind.DEPTH_CAMERA, 62, 60, 30, "playback_tick", 60, True, False),
    ],
    ids=[
        "imu-both-playback",
        "imu-both-physics",
        "imu-render-only",
        "imu-physics-only",
        "camera-render-only",
        "depth-camera-render-only",
    ],
)
def test_plan_rate_warning_names_each_limiting_rate(
    kind, rate, render, physics, trigger, achieved, render_limits, physics_limits
):
    plan = sensors.plan_rate(kind, rate, render_hz=render, physics_hz=physics)

    assert (plan.trigger, plan.step) == (trigger, 1)
    assert plan.achieved_hz == pytest.approx(achieved)
    assert plan.warning
    assert plan.warning.startswith(f"{kind.value} requested {rate:g} Hz, estimated {achieved:g} Hz")
    warning = plan.warning
    if render_limits:
        assert f"render rate {render:g} Hz" in warning
    else:
        assert "render" not in warning
    if physics_limits:
        assert f"physics rate {physics:g} Hz" in warning
        assert "sensors.physics_hz" in warning
        assert "physics-step trigger" in warning
    else:
        assert "physics" not in warning
    if render_limits and physics_limits:
        assert "both below the requested rate" in warning


@pytest.mark.parametrize("kind", [SensorKind.LIDAR_2D, SensorKind.LIDAR_3D])
def test_plan_rate_rejects_lidar_publish_rate(kind):
    with pytest.raises(ValueError):
        sensors.plan_rate(kind, 10, render_hz=60, physics_hz=200)


@pytest.mark.parametrize(
    ("name", "kind", "suffix", "has_info"),
    [
        ("front_cam", SensorKind.CAMERA, "image_raw", True),
        ("depth_cam", SensorKind.DEPTH_CAMERA, "image_raw", True),
        ("scan_lidar", SensorKind.LIDAR_2D, "scan", False),
        ("velo", SensorKind.LIDAR_3D, "points", False),
        ("imu_link", SensorKind.IMU, "data", False),
    ],
)
@pytest.mark.parametrize(
    ("namespace", "prefix"), [("", ""), ("robot", "/robot"), ("/a//b/", "/a/b")]
)
def test_topic_names(name, kind, suffix, has_info, namespace, prefix):
    assert topic_names(name, kind, namespace) == (
        f"{prefix}/{name}/{suffix}",
        f"{prefix}/{name}/camera_info" if has_info else None,
    )


@pytest.mark.parametrize(
    ("sensor", "topic", "info_topic", "message", "helper", "encoding"),
    [
        (
            SensorPrim(f"{HEAD}/front_cam", "front_cam", SensorKind.CAMERA, 640, 480),
            "/robot/front_cam/image_raw", "/robot/front_cam/camera_info",
            "Image", "rgb", "rgb8",
        ),
        (
            SensorPrim(
                f"{HEAD}/depth_cam", "depth_cam", SensorKind.DEPTH_CAMERA,
                320, 240, DEPTH_PRODUCT,
            ),
            "/robot/depth_cam/image_raw", "/robot/depth_cam/camera_info",
            "Image", "depth", "32FC1",
        ),
        (
            SensorPrim(f"{BASE}/scan_lidar", "scan_lidar", SensorKind.LIDAR_2D, rate_hz=10.0),
            "/robot/scan_lidar/scan", None, "LaserScan", "laser_scan", None,
        ),
        (
            SensorPrim(f"{BASE}/velo", "velo", SensorKind.LIDAR_3D, rate_hz=20.0),
            "/robot/velo/points", None, "PointCloud2", "point_cloud", None,
        ),
        (
            SensorPrim(f"{BASE}/imu_sensor", "imu_sensor", SensorKind.IMU),
            "/robot/imu_sensor/data", None, "Imu", None, None,
        ),
    ],
    ids=["camera", "depth-camera", "lidar-2d", "lidar-3d", "imu"],
)
def test_build_specs(sensor, topic, info_topic, message, helper, encoding):
    assert build_specs([sensor], namespace="robot") == [
        PublishSpec(
            prim_path=sensor.path,
            name=sensor.name,
            kind=sensor.kind,
            topic=topic,
            frame_id=sensor.name,
            msg_type=f"sensor_msgs/msg/{message}",
            qos=RELIABLE_QOS,
            rate_hz=sensor.rate_hz,
            info_topic=info_topic,
            width=sensor.width,
            height=sensor.height,
            encoding=encoding,
            render_product=sensor.render_product,
            helper_type=helper,
        )
    ]
    assert build_specs([sensor])[0].qos.reliability == "reliable"


def test_build_specs_preserves_input_order_and_propagates_custom_qos():
    inputs = [
        SensorPrim(f"{BASE}/z_imu", "z_imu", SensorKind.IMU),
        SensorPrim(f"{HEAD}/a_cam", "a_cam", SensorKind.CAMERA, 640, 480),
    ]
    qos = QosProfile(reliability="bestEffort", depth=5)
    specs = build_specs(inputs, qos=qos)

    assert [spec.prim_path for spec in specs] == [sensor.path for sensor in inputs]
    assert [spec.topic for spec in specs] == ["/z_imu/data", "/a_cam/image_raw"]
    assert [spec.qos for spec in specs] == [qos, qos]


@pytest.mark.parametrize("other_kind", [SensorKind.CAMERA, SensorKind.IMU])
def test_build_specs_rejects_duplicate_topic_or_frame_id(other_kind):
    first = SensorPrim(f"{HEAD}/shared", "shared", SensorKind.CAMERA, 640, 480)
    second = SensorPrim(f"{BASE}/shared", "shared", other_kind, 640, 480)

    with pytest.raises(ValueError) as exc_info:
        build_specs([first, second])

    assert first.path in str(exc_info.value)
    assert second.path in str(exc_info.value)


@pytest.mark.parametrize("name", ["1cam", "a-b"])
def test_build_specs_rejects_invalid_name(name):
    with pytest.raises(ValueError):
        build_specs([SensorPrim(f"{HEAD}/{name}", name, SensorKind.IMU)])


def test_graph_node_type_constants():
    assert {
        name: getattr(sensors, name)
        for name in (
            "TICK", "CONTEXT", "RENDER_PRODUCT", "RUN_ONCE", "CAMERA_HELPER",
            "CAMERA_INFO_HELPER", "LIDAR_HELPER", "READ_SIM_TIME", "READ_IMU",
            "PUBLISH_IMU",
        )
    } == {
        "TICK": TICK,
        "CONTEXT": CONTEXT,
        "RENDER_PRODUCT": RENDER_PRODUCT,
        "RUN_ONCE": RUN_ONCE,
        "CAMERA_HELPER": CAMERA_HELPER,
        "CAMERA_INFO_HELPER": CAMERA_INFO_HELPER,
        "LIDAR_HELPER": LIDAR_HELPER,
        "READ_SIM_TIME": READ_SIM_TIME,
        "READ_IMU": READ_IMU,
        "PUBLISH_IMU": PUBLISH_IMU,
    }


def assert_graph_edits(spec, nodes, values, connections, publishers):
    actual_nodes, actual_values, actual_connections = graph_edits(spec)
    assert actual_nodes == [("OnPlaybackTick", TICK), ("Context", CONTEXT), *nodes]

    actual_values = dict(actual_values)
    for publisher, topic in publishers.items():
        values.update({
            f"{publisher}.inputs:topicName": topic,
            f"{publisher}.inputs:frameId": spec.frame_id,
            f"{publisher}.inputs:qosProfile": spec.qos.to_json(),
        })
        connections.add(("Context.outputs:context", f"{publisher}.inputs:context"))

    assert actual_values == values
    assert set(actual_connections) == connections
    return actual_values


@pytest.mark.parametrize(
    ("kind", "helper_type", "encoding", "render_product"),
    [
        (SensorKind.CAMERA, "rgb", "rgb8", None),
        (SensorKind.DEPTH_CAMERA, "depth", "32FC1", DEPTH_PRODUCT),
    ],
)
@pytest.mark.parametrize(
    "step", [None, 1, 2, 4], ids=["default", "every-frame", "skip-one", "skip-three"]
)
def test_camera_graph_edits(kind, helper_type, encoding, render_product, step):
    spec = PublishSpec(
        f"{HEAD}/optical", "optical", kind, "/robot/optical/image_raw",
        "optical_frame", "sensor_msgs/msg/Image",
        QosProfile(reliability="bestEffort", depth=5),
        info_topic="/robot/optical/camera_info", width=800, height=600,
        encoding=encoding, render_product=render_product, helper_type=helper_type,
    )
    values = {
        "RenderProduct.inputs:cameraPrim": spec.prim_path,
        "RenderProduct.inputs:width": 800,
        "RenderProduct.inputs:height": 600,
        "ImagePublish.inputs:type": helper_type,
        "ImagePublish.inputs:resetSimulationTimeOnStop": True,
        "CameraInfoPublish.inputs:resetSimulationTimeOnStop": True,
    }
    if render_product is not None:
        values["RenderProduct.inputs:renderProductPrim"] = render_product
    if step is not None:
        spec = replace(spec, publish_hz=60 / step, step=step)
        if step > 1:
            values["ImagePublish.inputs:frameSkipCount"] = step - 1
            values["CameraInfoPublish.inputs:frameSkipCount"] = step - 1

    actual_values = assert_graph_edits(
        spec,
        [
            ("RenderProduct", RENDER_PRODUCT),
            ("ImagePublish", CAMERA_HELPER),
            ("CameraInfoPublish", CAMERA_INFO_HELPER),
        ],
        values,
        {
            ("OnPlaybackTick.outputs:tick", "RenderProduct.inputs:execIn"),
            ("RenderProduct.outputs:execOut", "ImagePublish.inputs:execIn"),
            ("RenderProduct.outputs:execOut", "CameraInfoPublish.inputs:execIn"),
            ("RenderProduct.outputs:renderProductPath", "ImagePublish.inputs:renderProductPath"),
            ("RenderProduct.outputs:renderProductPath", "CameraInfoPublish.inputs:renderProductPath"),
        },
        {"ImagePublish": spec.topic, "CameraInfoPublish": spec.info_topic},
    )
    if render_product is None:
        assert "RenderProduct.inputs:renderProductPrim" not in actual_values


@pytest.mark.parametrize(
    ("kind", "helper_type", "suffix", "message"),
    [
        (SensorKind.LIDAR_2D, "laser_scan", "scan", "LaserScan"),
        (SensorKind.LIDAR_3D, "point_cloud", "points", "PointCloud2"),
    ],
)
def test_lidar_graph_edits(kind, helper_type, suffix, message):
    spec = PublishSpec(
        f"{BASE}/lidar", "lidar", kind, f"/robot/lidar/{suffix}", "lidar_frame",
        f"sensor_msgs/msg/{message}", QosProfile(depth=5), rate_hz=10.0, helper_type=helper_type,
    )
    assert_graph_edits(
        spec,
        [("RunOnce", RUN_ONCE), ("RenderProduct", RENDER_PRODUCT), ("LidarPublish", LIDAR_HELPER)],
        {
            "RenderProduct.inputs:cameraPrim": spec.prim_path,
            "LidarPublish.inputs:type": helper_type,
            "LidarPublish.inputs:resetSimulationTimeOnStop": True,
        },
        {
            ("OnPlaybackTick.outputs:tick", "RunOnce.inputs:execIn"),
            ("RunOnce.outputs:step", "RenderProduct.inputs:execIn"),
            ("RenderProduct.outputs:execOut", "LidarPublish.inputs:execIn"),
            ("RenderProduct.outputs:renderProductPath", "LidarPublish.inputs:renderProductPath"),
        },
        {"LidarPublish": spec.topic},
    )


def test_imu_graph_edits():
    spec = PublishSpec(
        f"{BASE}/imu_sensor", "imu_sensor", SensorKind.IMU, "/robot/imu_sensor/data",
        "imu_frame", "sensor_msgs/msg/Imu", QosProfile(depth=5),
    )
    actual_values = assert_graph_edits(
        spec,
        [("ReadSimTime", READ_SIM_TIME), ("ReadIMU", READ_IMU), ("ImuPublish", PUBLISH_IMU)],
        {
            "ReadSimTime.inputs:resetOnStop": True,
            "ReadIMU.inputs:imuPrim": spec.prim_path,
        },
        {
            ("OnPlaybackTick.outputs:tick", "ReadIMU.inputs:execIn"),
            ("ReadIMU.outputs:execOut", "ImuPublish.inputs:execIn"),
            ("ReadIMU.outputs:angVel", "ImuPublish.inputs:angularVelocity"),
            ("ReadIMU.outputs:linAcc", "ImuPublish.inputs:linearAcceleration"),
            ("ReadIMU.outputs:orientation", "ImuPublish.inputs:orientation"),
            ("ReadSimTime.outputs:simulationTime", "ImuPublish.inputs:timeStamp"),
        },
        {"ImuPublish": spec.topic},
    )
    assert "ReadIMU.inputs:readGravity" not in actual_values


@pytest.mark.parametrize(
    ("trigger", "step", "node", "node_type", "output", "rate"),
    [
        ("playback_tick", 3, "OnPlaybackTick", TICK, "tick", 20),
        ("physics_step", 1, "OnPhysicsStep", PHYSICS_STEP, "step", 200),
        ("physics_step", 4, "OnPhysicsStep", PHYSICS_STEP, "step", 100),
    ],
)
def test_rated_imu_graph_edits(publish_specs, trigger, step, node, node_type, output, rate):
    default = publish_specs[0]
    spec = replace(default, trigger=trigger, step=step, publish_hz=rate)
    default_nodes, default_values, default_connections = graph_edits(default)
    expected_nodes = dict(default_nodes)
    del expected_nodes["OnPlaybackTick"]
    expected_nodes[node] = node_type
    expected_values = dict(default_values)
    expected_connections = set(default_connections) - {
        ("OnPlaybackTick.outputs:tick", "ReadIMU.inputs:execIn"),
    }
    trigger_output = f"{node}.outputs:{output}"
    if step > 1:
        expected_nodes["Gate"] = SIMULATION_GATE
        expected_values["Gate.inputs:step"] = step
        expected_connections.update([
            (trigger_output, "Gate.inputs:execIn"),
            ("Gate.outputs:execOut", "ReadIMU.inputs:execIn"),
        ])
    else:
        expected_connections.add((trigger_output, "ReadIMU.inputs:execIn"))

    nodes, values, connections = graph_edits(spec)

    assert dict(nodes) == expected_nodes
    assert dict(values) == expected_values
    assert set(connections) == expected_connections


class FakeOg:
    class GraphPipelineStage:
        GRAPH_PIPELINE_STAGE_SIMULATION = object()
        GRAPH_PIPELINE_STAGE_ONDEMAND = object()

    class FakeController:
        class Keys:
            CREATE_NODES = object()
            SET_VALUES = object()
            CONNECT = object()

        def __init__(self):
            self.calls = []

        def edit(self, graph_spec, edits):
            graph = object()
            self.calls.append(("edit", graph_spec, edits, graph))
            return graph, [], [], {}

        def evaluate_sync(self, graph):
            self.calls.append(("evaluate_sync", graph))

    def __init__(self):
        self.Controller = self.FakeController()


@pytest.fixture
def publish_specs():
    return [
        PublishSpec(
            f"{BASE}/imu_sensor", "imu_sensor", SensorKind.IMU, "/imu_sensor/data",
            "imu_sensor", "sensor_msgs/msg/Imu", RELIABLE_QOS,
        ),
        PublishSpec(
            f"{HEAD}/front_cam", "front_cam", SensorKind.CAMERA, "/front_cam/image_raw",
            "front_cam", "sensor_msgs/msg/Image", RELIABLE_QOS,
            info_topic="/front_cam/camera_info", width=640, height=480,
            encoding="rgb8", helper_type="rgb",
        ),
    ]


@pytest.mark.parametrize("trigger", ["playback_tick", "physics_step"])
def test_apply_specs_edits_and_evaluates_each_graph_in_order(publish_specs, trigger):
    og = FakeOg()
    stages = og.GraphPipelineStage
    if trigger == "physics_step":
        publish_specs[0] = replace(publish_specs[0], trigger=trigger, publish_hz=200)
    paths = apply_specs(publish_specs, og)
    assert paths == [
        "/World/isaac_ros_io/sensors/imu_sensor",
        "/World/isaac_ros_io/sensors/front_cam",
    ]

    calls = og.Controller.calls
    assert len(calls) == 2 * len(publish_specs)
    keys = og.Controller.Keys
    for index, (path, spec) in enumerate(zip(paths, publish_specs)):
        nodes, values, connects = graph_edits(spec)
        edit_call, evaluate_call = calls[2 * index:2 * index + 2]
        graph = edit_call[3]
        stage = (
            stages.GRAPH_PIPELINE_STAGE_ONDEMAND if index == 0 and trigger == "physics_step"
            else stages.GRAPH_PIPELINE_STAGE_SIMULATION
        )
        assert edit_call[:3] == (
            "edit",
            {"graph_path": path, "evaluator_name": "execution", "pipeline_stage": stage},
            {keys.CREATE_NODES: nodes, keys.SET_VALUES: values, keys.CONNECT: connects},
        )
        assert evaluate_call[0] == "evaluate_sync"
        assert evaluate_call[1] is graph


def test_apply_specs_strips_trailing_slash_from_graph_root(publish_specs):
    og = FakeOg()
    assert apply_specs(publish_specs, og, graph_root="/Custom/Sensors/") == [
        "/Custom/Sensors/imu_sensor",
        "/Custom/Sensors/front_cam",
    ]
    assert og.Controller.calls[0][1]["graph_path"] == "/Custom/Sensors/imu_sensor"
    assert og.Controller.calls[2][1]["graph_path"] == "/Custom/Sensors/front_cam"


def test_apply_specs_rejects_relative_graph_root(publish_specs):
    og = FakeOg()
    with pytest.raises(ValueError):
        apply_specs(publish_specs, og, graph_root="relative/sensors")
    assert og.Controller.calls == []


def test_apply_specs_empty_input_makes_no_controller_calls():
    og = FakeOg()
    assert apply_specs([], og) == []
    assert og.Controller.calls == []


def define_depth_product(stage, path, camera_path, width=320, height=240):
    from pxr import Gf, Sdf, UsdRender

    product = UsdRender.Product.Define(stage, path)
    product.GetPrim().SetMetadata(
        "apiSchemas", Sdf.TokenListOp.CreateExplicit(["OmniSensorDepthSensorSingleViewAPI"])
    )
    product.CreateResolutionAttr(Gf.Vec2i(width, height))
    product.CreateCameraRel().SetTargets([camera_path])
    return product


@pytest.fixture
def robot_stage():
    pytest.importorskip("pxr", reason="pxr (OpenUSD) not importable in this interpreter")
    from pxr import Sdf, Usd, UsdGeom, UsdPhysics, UsdRender

    stage = Usd.Stage.CreateInMemory()
    UsdGeom.Xform.Define(stage, ROBOT)
    base = UsdGeom.Xform.Define(stage, BASE)
    UsdPhysics.RigidBodyAPI.Apply(base.GetPrim())
    UsdGeom.Xform.Define(stage, HEAD)

    def define_camera(path, width, height):
        camera = UsdGeom.Camera.Define(stage, path)
        camera.CreateHorizontalApertureAttr(20.955)
        camera.CreateVerticalApertureAttr(20.955 * height / width)
        camera.CreateFocalLengthAttr(24.0)
        return camera

    front = define_camera(f"{HEAD}/front_cam", 640, 480)
    depth = define_camera(f"{HEAD}/depth_cam", 320, 240)
    product = define_depth_product(stage, DEPTH_PRODUCT, depth.GetPath())
    var = UsdRender.Var.Define(stage, f"{DEPTH_PRODUCT}/DistanceToImagePlaneSD")
    var.CreateSourceNameAttr(var.GetPrim().GetName())
    product.CreateOrderedVarsRel().SetTargets([var.GetPath()])
    define_depth_product(stage, "/Render/front_cam_RenderProduct", front.GetPath())

    for name, rate, elevations in [
        ("scan_lidar", 10, [0.0]),
        ("velo", 20, [-15.0, -5.0, 5.0, 15.0]),
    ]:
        lidar = stage.DefinePrim(f"{BASE}/{name}", "OmniLidar")
        lidar.SetMetadata(
            "apiSchemas", Sdf.TokenListOp.CreateExplicit(["OmniSensorGenericLidarCoreAPI"])
        )
        lidar.CreateAttribute("omni:sensor:Core:scanRateBaseHz", Sdf.ValueTypeNames.UInt).Set(rate)
        lidar.CreateAttribute(
            "omni:sensor:Core:emitterState:s001:elevationDeg", Sdf.ValueTypeNames.FloatArray
        ).Set(elevations)

    stage.DefinePrim(f"{BASE}/imu_sensor", "IsaacImuSensor")
    UsdGeom.Xform.Define(stage, f"{ROBOT}/decoration")
    UsdGeom.Mesh.Define(stage, f"{BASE}/visual")
    define_camera("/World/other/outside_camera", 640, 480)
    stage.DefinePrim("/World/other/outside_imu", "IsaacImuSensor")
    return stage


@pytest.mark.parametrize("width", [None, 640])
def test_discover_sensors_in_prim_range_order(robot_stage, width):
    options = {} if width is None else {"default_width": width}
    rgb_width, rgb_height = (1280, 960) if width is None else (640, 480)
    assert discover_sensors(robot_stage, ROBOT, **options) == [
        SensorPrim(f"{BASE}/scan_lidar", "scan_lidar", SensorKind.LIDAR_2D, rate_hz=10.0),
        SensorPrim(f"{BASE}/velo", "velo", SensorKind.LIDAR_3D, rate_hz=20.0),
        SensorPrim(f"{BASE}/imu_sensor", "imu_sensor", SensorKind.IMU),
        SensorPrim(f"{HEAD}/front_cam", "front_cam", SensorKind.CAMERA, rgb_width, rgb_height),
        SensorPrim(
            f"{HEAD}/depth_cam", "depth_cam", SensorKind.DEPTH_CAMERA,
            320, 240, DEPTH_PRODUCT,
        ),
    ]


def test_discover_sensors_ignores_render_product_without_depth_api(robot_stage):
    from pxr import Gf, UsdRender

    camera_path = f"{HEAD}/front_cam"
    product = UsdRender.Product.Define(robot_stage, "/World/front_rgb_RenderProduct")
    product.CreateResolutionAttr(Gf.Vec2i(320, 240))
    product.CreateCameraRel().SetTargets([camera_path])

    assert discover_sensors(robot_stage, ROBOT)[-2] == SensorPrim(
        camera_path, "front_cam", SensorKind.CAMERA, 1280, 960
    )


def test_discover_sensors_rounds_rgb_height(robot_stage):
    camera_path = f"{HEAD}/front_cam"
    camera = robot_stage.GetPrimAtPath(camera_path)
    camera.GetAttribute("horizontalAperture").Set(3.0)
    camera.GetAttribute("verticalAperture").Set(2.0)

    assert discover_sensors(robot_stage, ROBOT, default_width=1282)[-2] == SensorPrim(
        camera_path, "front_cam", SensorKind.CAMERA, 1282, 855
    )


def test_discover_sensors_first_depth_product_wins(robot_stage):
    camera_path = f"{HEAD}/depth_cam"
    second_product = f"{DEPTH_PRODUCT}_second"
    define_depth_product(robot_stage, second_product, camera_path, 160, 120)
    paths = [str(prim.GetPath()) for prim in robot_stage.Traverse()]
    assert paths.index(DEPTH_PRODUCT) < paths.index(second_product)

    assert discover_sensors(robot_stage, ROBOT)[-1] == SensorPrim(
        camera_path, "depth_cam", SensorKind.DEPTH_CAMERA, 320, 240, DEPTH_PRODUCT
    )


def test_discover_sensors_uses_distinct_elevations_and_optional_scan_rate(robot_stage):
    lidar = robot_stage.GetPrimAtPath(f"{BASE}/scan_lidar")
    lidar.GetAttribute("omni:sensor:Core:emitterState:s001:elevationDeg").Set([2.0, 2.0])
    lidar.GetAttribute("omni:sensor:Core:scanRateBaseHz").Clear()

    assert discover_sensors(robot_stage, ROBOT)[0] == SensorPrim(
        f"{BASE}/scan_lidar", "scan_lidar", SensorKind.LIDAR_2D
    )


def test_discover_sensors_requires_exact_camera_relationship_targets(robot_stage):
    from pxr import UsdRender

    product = UsdRender.Product.Get(robot_stage, DEPTH_PRODUCT)
    product.GetCameraRel().SetTargets([f"{HEAD}/depth_cam", f"{HEAD}/front_cam"])

    assert discover_sensors(robot_stage, ROBOT)[-1] == SensorPrim(
        f"{HEAD}/depth_cam", "depth_cam", SensorKind.CAMERA, 1280, 960
    )


def test_discover_sensors_skips_depth_product_without_camera_relationship(robot_stage):
    product = robot_stage.GetPrimAtPath(DEPTH_PRODUCT)
    product.RemoveProperty("camera")

    assert discover_sensors(robot_stage, ROBOT)[-1] == SensorPrim(
        f"{HEAD}/depth_cam", "depth_cam", SensorKind.CAMERA, 1280, 960
    )


def test_discover_sensors_rejects_depth_product_without_authored_resolution(robot_stage):
    product = robot_stage.GetPrimAtPath(DEPTH_PRODUCT)
    product.RemoveProperty("resolution")

    with pytest.raises(ValueError, match=DEPTH_PRODUCT):
        discover_sensors(robot_stage, ROBOT)


def test_discover_sensors_rejects_nonpositive_depth_resolution(robot_stage):
    from pxr import Gf

    product = robot_stage.GetPrimAtPath(DEPTH_PRODUCT)
    product.GetAttribute("resolution").Set(Gf.Vec2i(0, 240))

    with pytest.raises(ValueError, match=DEPTH_PRODUCT):
        discover_sensors(robot_stage, ROBOT)


def test_discover_sensors_rejects_invalid_robot_path(robot_stage):
    with pytest.raises(ValueError, match="/World/missing"):
        discover_sensors(robot_stage, "/World/missing")


def test_discover_sensors_rejects_lidar_without_core_api(robot_stage):
    path = f"{BASE}/scan_lidar"
    robot_stage.GetPrimAtPath(path).ClearMetadata("apiSchemas")

    with pytest.raises(ValueError, match=path):
        discover_sensors(robot_stage, ROBOT)


@pytest.mark.parametrize("missing_attribute", [True, False], ids=["missing", "empty"])
def test_discover_sensors_rejects_lidar_without_elevations(robot_stage, missing_attribute):
    path = f"{BASE}/scan_lidar"
    lidar = robot_stage.GetPrimAtPath(path)
    attribute = "omni:sensor:Core:emitterState:s001:elevationDeg"
    if missing_attribute:
        lidar.RemoveProperty(attribute)
    else:
        lidar.GetAttribute(attribute).Set([])

    with pytest.raises(ValueError, match=path):
        discover_sensors(robot_stage, ROBOT)


@pytest.mark.parametrize(
    ("aperture", "value"),
    [("horizontalAperture", 0.0), ("horizontalAperture", -1.0), ("verticalAperture", -1.0)],
)
def test_discover_sensors_rejects_nonpositive_aperture(robot_stage, aperture, value):
    path = f"{HEAD}/front_cam"
    robot_stage.GetPrimAtPath(path).GetAttribute(aperture).Set(value)

    with pytest.raises(ValueError, match=path):
        discover_sensors(robot_stage, ROBOT)


@pytest.mark.parametrize("width", [0, -1, True, 640.0])
def test_discover_sensors_rejects_invalid_default_width(robot_stage, width):
    with pytest.raises(ValueError, match="default_width"):
        discover_sensors(robot_stage, ROBOT, default_width=width)


def test_setup_sensor_publishers(robot_stage):
    og = FakeOg()
    qos = QosProfile(depth=5)
    specs = setup_sensor_publishers(
        robot_stage, ROBOT, og, namespace="robot", graph_root="/Custom/Sensors/",
        default_width=640, qos=qos,
    )

    assert [spec.topic for spec in specs] == [
        "/robot/scan_lidar/scan",
        "/robot/velo/points",
        "/robot/imu_sensor/data",
        "/robot/front_cam/image_raw",
        "/robot/depth_cam/image_raw",
    ]
    assert all(spec.qos == qos for spec in specs)
    assert (specs[3].width, specs[3].height) == (640, 480)
    edit_calls = [call for call in og.Controller.calls if call[0] == "edit"]
    assert [call[1]["graph_path"] for call in edit_calls] == [
        f"/Custom/Sensors/{spec.name}" for spec in specs
    ]
