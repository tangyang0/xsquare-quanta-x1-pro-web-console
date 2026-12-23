"""Emit framed JPEGs with source timestamps from one ROS clock domain."""

import math
import struct
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, JointState


def main():
    rclpy.init()
    node = rclpy.create_node("desktop_three_view_record")
    latest = {}
    began = time.monotonic()

    def receive(index, msg):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if (
            stamp <= latest.get(index, 0)
            or not -0.1 <= (time.time_ns() - stamp) * 1e-9 < 1
        ):
            return
        data = bytes(msg.data).rstrip(b"\x00")
        if not data.startswith(b"\xff\xd8") or not data.endswith(b"\xff\xd9"):
            return
        latest[index] = stamp
        sys.stdout.buffer.write(struct.pack("!BQI", index, stamp, len(data)) + data)
        sys.stdout.buffer.flush()

    names = [f"{side}_arm_joint{i}" for side in ("left", "right") for i in range(1, 7)]
    names.extend(["left_arm_gripper", "right_arm_gripper"])
    last_joint = 0

    def feedback(msg):
        nonlocal last_joint
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if (
            stamp - last_joint < 19_000_000
            or not -100_000_000 <= time.time_ns() - stamp < 200_000_000
        ):
            return
        state = dict(zip(msg.name, msg.position, strict=True))
        values = [state[k] for k in names]
        if not all(map(math.isfinite, values)):
            return
        last_joint = stamp
        sys.stdout.buffer.write(struct.pack("!BQI14d", 3, stamp, 112, *values))
        sys.stdout.buffer.flush()

    try:
        node.create_subscription(
            JointState, "/joint_states", feedback, qos_profile_sensor_data
        )
        for i, topic in enumerate(sys.argv[2:]):
            node.create_subscription(
                CompressedImage,
                topic,
                lambda msg, k=i: receive(k, msg),
                qos_profile_sensor_data,
            )
        while time.monotonic() - began < float(sys.argv[1]):
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
