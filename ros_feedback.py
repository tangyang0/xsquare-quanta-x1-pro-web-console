"""Container-side, subscription-only ROS worker. stdin EOF ends the worker."""
import json
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


def main():
    rclpy.init()
    node = Node("quanta_console_read_only_feedback")
    stopping = threading.Event()
    last = {}
    subscriptions = []

    def receive(topic, message):
        now = time.monotonic()
        if now - last.get(topic, 0) < .02:
            return
        last[topic] = now
        print(json.dumps(dict(topic=topic, stamp=message.header.stamp.sec + message.header.stamp.nanosec / 1e9,
            names=list(message.name), positions=list(message.position),
            velocities=list(message.velocity), efforts=list(message.effort))), flush=True)

    for side in ("left", "right"):
        for part in ("arm", "gripper"):
            topic = f"/{side}_{part}/joint_states"
            subscriptions.append(node.create_subscription(JointState, topic,
                lambda message, topic=topic: receive(topic, message), qos_profile_sensor_data))

    def watch_parent():
        sys.stdin.buffer.read(1)
        stopping.set()

    threading.Thread(target=watch_parent, daemon=True).start()
    try:
        while not stopping.is_set():
            rclpy.spin_once(node, timeout_sec=.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
