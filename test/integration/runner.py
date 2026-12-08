#!/usr/bin/env python3
"""Run the ROS I/O integration check in Isaac Sim.

Usage: /isaac-sim/python.sh test/integration/runner.py --usd robot.usd --robot-prim /Robot
"""

import argparse
import json
import math
import shlex
import sys
import time
import tomllib
import traceback
from pathlib import Path


ENGINES = ("physx", "newton")
REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_PLUGIN_TOML = REPO_ROOT / "plugin.toml"
PLAY_RATE_HZ = 60
EXIT_OK = 0
EXIT_FAILURE = 1


def _positive_seconds(value):
    seconds = float(value)
    if not math.isfinite(seconds) or seconds <= 0:
        raise argparse.ArgumentTypeError("expected a finite positive number")
    return seconds


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--usd", required=True)
    parser.add_argument("--robot-prim", required=True)
    parser.add_argument("--engine", choices=ENGINES, default="physx")
    parser.add_argument("--seconds", type=_positive_seconds, default=10.0)
    parser.add_argument("--headless", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--plugin-toml", type=Path, default=DEFAULT_PLUGIN_TOML)
    parser.add_argument("--kit-arg", action="append", default=[])
    parser.add_argument("--timeout", type=_positive_seconds)
    args = parser.parse_args(argv)
    if "://" not in args.usd and not Path(args.usd).expanduser().is_file():
        parser.error(f"USD file does not exist: {args.usd}")
    if not args.robot_prim.startswith("/") or args.robot_prim == "/":
        parser.error("--robot-prim must be an absolute prim path below /")
    return args


def load_plugin_kit_args(path):
    with Path(path).open("rb") as manifest:
        kit_args = tomllib.load(manifest).get("kit_args", "")
    if not isinstance(kit_args, str):
        raise ValueError("kit_args must be a string")
    return shlex.split(kit_args)


def engine_kit_args(engine):
    if engine not in ENGINES:
        raise ValueError(f"Unknown physics engine: {engine}")
    args = [f"--/exts/isaacsim.core.simulation_manager/default_engine={engine}"]
    if engine == "newton":
        args.extend(["--enable", "isaacsim.physics.newton"])
    return args


def build_kit_args(engine, plugin_args, extra_args=()):
    return [*engine_kit_args(engine), *plugin_args, *extra_args]


def simulation_app_config(headless, kit_args):
    return {"headless": headless, "extra_args": list(kit_args)}


def play_settings(rate_hz=PLAY_RATE_HZ):
    if isinstance(rate_hz, bool) or not isinstance(rate_hz, int) or rate_hz <= 0:
        raise ValueError("rate_hz must be a positive integer")
    return {
        "/app/runLoops/main/rateLimitEnabled": True,
        "/app/runLoops/main/rateLimitFrequency": rate_hz,
        "/app/player/useFixedTimeStepping": True,
    }


def apply_play_settings(settings, values):
    for key, value in values.items():
        settings.set(key, value)


def attach_config(usd, robot_prim):
    usd_path = usd if "://" in usd else str(Path(usd).expanduser().resolve())
    return {"usd_path": usd_path, "robot_prim": robot_prim}


def wall_timeout(seconds, timeout=None):
    return max(60.0, 4 * seconds) if timeout is None else timeout


def loop_state(sim_time, wall_elapsed, seconds, timeout):
    if sim_time >= seconds:
        return "done"
    if wall_elapsed >= timeout:
        return "timeout"
    return "running"


def format_status(status, **fields):
    return "isaac_ros_io runner: " + json.dumps({"status": status, **fields}, sort_keys=True)


def _open_stage(app, usd_path):
    import omni.usd
    from isaacsim.core.experimental.utils.stage import is_stage_loading, open_stage

    opened, stage = open_stage(usd_path)
    if not opened or stage is None:
        raise RuntimeError(f"Could not open USD stage: {usd_path}")

    context = omni.usd.get_context()
    for updates in range(601):
        if not is_stage_loading() and context.get_stage_state() == omni.usd.StageState.OPENED:
            return stage
        if updates < 600:
            app.update()
    raise RuntimeError(f"USD stage did not finish opening after 600 updates: {usd_path}")


def _play():
    import carb.settings
    import omni.timeline
    from isaacsim.core.experimental.utils.app import play

    timeline = omni.timeline.get_timeline_interface()
    timeline.set_looping(False)
    timeline.set_end_time(1e10)
    apply_play_settings(carb.settings.get_settings(), play_settings())
    play()
    return timeline


def _step(app, timeline, seconds, timeout):
    start = time.monotonic()
    updates = 0
    while app.is_running():
        app.update()
        updates += 1
        sim_time = timeline.get_current_time()
        wall_elapsed = time.monotonic() - start
        state = loop_state(sim_time, wall_elapsed, seconds, timeout)
        if state == "done":
            return sim_time, wall_elapsed, updates
        if state == "timeout":
            raise RuntimeError(f"Reached {sim_time:.3f} s of simulation time at the {timeout:g} s wall timeout")
    raise RuntimeError("app stopped before reaching the requested simulation time")


def run(args) -> int:
    app = None
    code = EXIT_FAILURE
    fields = {"engine": args.engine, "usd": args.usd, "robot_prim": args.robot_prim}
    try:
        kit_args = build_kit_args(args.engine, load_plugin_kit_args(args.plugin_toml), args.kit_arg)
        src_path = str(REPO_ROOT / "src")
        if src_path not in sys.path:
            sys.path.insert(0, src_path)

        from isaacsim import SimulationApp

        app = SimulationApp(simulation_app_config(args.headless, kit_args))

        from isaacsim.core.simulation_manager import SimulationManager

        active = SimulationManager.get_active_physics_engine()
        if active != args.engine:
            raise RuntimeError(f"configured physics engine {args.engine}, but Kit started {active}")

        config = attach_config(args.usd, args.robot_prim)
        stage = _open_stage(app, config["usd_path"])
        if not stage.GetPrimAtPath(args.robot_prim).IsValid():
            raise RuntimeError(f"Robot prim does not exist: {args.robot_prim}")

        import isaac_ros_io

        isaac_ros_io.attach(stage, args.robot_prim, config)
        if args.engine == "newton":
            # Isaac Sim 6.2 (isaacsim.core.simulation_manager 1.8.0) deprecates
            # enable_warm_start_callback in favor of enable_default_callbacks.
            # enable_warm_start=True re-arms the same timeline PLAY subscription
            # that initializes Newton physics, so call it before play().
            SimulationManager.enable_default_callbacks(enable_warm_start=True)

        timeline = _play()
        sim_time, wall_elapsed, updates = _step(
            app, timeline, args.seconds, wall_timeout(args.seconds, args.timeout)
        )
        print(
            format_status(
                "ok", **fields, sim_time=round(sim_time, 3),
                wall_time=round(wall_elapsed, 3), updates=updates,
            ),
            flush=True,
        )
        code = EXIT_OK
    except Exception as exc:
        traceback.print_exc()
        print(format_status("error", **fields, error=str(exc)), flush=True)
    finally:
        if app is not None:
            sys.stdout.flush()
            sys.stderr.flush()
            app.close(exit_code=code)
    return code


def main(argv=None) -> int:
    return run(parse_args(argv))


if __name__ == "__main__":
    sys.exit(main())
