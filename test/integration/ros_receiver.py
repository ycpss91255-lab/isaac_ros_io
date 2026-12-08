#!/usr/bin/env python3
"""Collect ROS 2 topic statistics in a sourced ROS Humble environment.

Usage: python3 test/integration/ros_receiver.py --seconds 10 --strict
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time


def stamp_to_sec(sec, nanosec):
    return sec + nanosec / 1_000_000_000


def rate_hz(times):
    if len(times) < 2:
        return None
    span = times[-1] - times[0]
    return (len(times) - 1) / span if span > 0 else None


class TopicStats:
    def __init__(self, topic):
        self.topic = topic
        self.stamps = []
        self.received = []
        self.non_monotonic = 0
        self.names = set()

    def add(self, stamp, received, names=()):
        if stamp is not None:
            if self.stamps and stamp < self.stamps[-1]:
                self.non_monotonic += 1
            self.stamps.append(stamp)
        self.received.append(received)
        self.names.update(names)

    def to_dict(self):
        return {
            "topic": self.topic,
            "count": len(self.received),
            "stamp_rate_hz": rate_hz(self.stamps),
            "wall_rate_hz": rate_hz(self.received),
            "first_stamp": self.stamps[0] if self.stamps else None,
            "last_stamp": self.stamps[-1] if self.stamps else None,
            "non_monotonic": self.non_monotonic,
            "names": sorted(self.names),
        }


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--seconds", type=float, default=10.0)
    parser.add_argument("--clock-topic", default="/clock")
    parser.add_argument("--joint-states-topic", default="/joint_states")
    parser.add_argument("--camera-topic")
    parser.add_argument("--strict", action="store_true")
    args = parser.parse_args(argv)
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("--seconds must be a finite positive number")
    return args


def build_report(stats, duration):
    return {"duration_sec": duration, "topics": {item.topic: item.to_dict() for item in stats}}


def exit_code(report, strict):
    return int(strict and any(topic["count"] == 0 for topic in report["topics"].values()))


def main(argv=None) -> int:
    args = parse_args(argv)

    import rclpy
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Image, JointState

    qos = QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=100
    )
    clock = TopicStats(args.clock_topic)
    joints = TopicStats(args.joint_states_topic)
    stats = [clock, joints]

    def on_clock(msg):
        clock.add(stamp_to_sec(msg.clock.sec, msg.clock.nanosec), time.monotonic())

    def on_joints(msg):
        stamp = msg.header.stamp
        joints.add(stamp_to_sec(stamp.sec, stamp.nanosec), time.monotonic(), names=msg.name)

    rclpy.init()
    try:
        node = rclpy.create_node("isaac_ros_io_receiver")
        try:
            node.create_subscription(Clock, clock.topic, on_clock, qos)
            node.create_subscription(JointState, joints.topic, on_joints, qos)
            if args.camera_topic:
                camera = TopicStats(args.camera_topic)
                stats.append(camera)

                def on_image(msg):
                    stamp = msg.header.stamp
                    camera.add(stamp_to_sec(stamp.sec, stamp.nanosec), time.monotonic())

                node.create_subscription(Image, camera.topic, on_image, qos)

            start = time.monotonic()
            while time.monotonic() - start < args.seconds:
                rclpy.spin_once(node, timeout_sec=0.1)
            duration = time.monotonic() - start
            report = build_report(stats, round(duration, 3))
            print(json.dumps(report, indent=2, sort_keys=True))
        finally:
            node.destroy_node()
    finally:
        rclpy.shutdown()
    return exit_code(report, args.strict)


if __name__ == "__main__":
    sys.exit(main())
