"""Container-side, subscription-only ROS worker. stdin EOF ends the worker."""
import json
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped


def main():
    rclpy.init()
    node = Node("wallx_quanta_read_only_feedback")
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

    def receive_pose(topic, message):
        now = time.monotonic()
        if now - last.get(topic, 0) < .02:
            return
        last[topic] = now
        p, q = message.pose.position, message.pose.orientation
        print(json.dumps(dict(topic=topic, stamp=message.header.stamp.sec + message.header.stamp.nanosec / 1e9,
            frame=message.header.frame_id, position=[p.x, p.y, p.z],
            orientation=[q.x, q.y, q.z, q.w])), flush=True)

    for side in ("left", "right"):
        pose_topic = f"/{side}_arm/end_pose"
        subscriptions.append(node.create_subscription(PoseStamped, pose_topic,
            lambda message, topic=pose_topic: receive_pose(topic, message), qos_profile_sensor_data))
        for part in ("arm", "gripper"):
            topic = f"/{side}_{part}/joint_states"
            subscriptions.append(node.create_subscription(JointState, topic,
                lambda message, topic=topic: receive(topic, message), qos_profile_sensor_data))

    head_topic = '/head/joint_states'
    subscriptions.append(node.create_subscription(JointState, head_topic,
        lambda message: receive(head_topic, message), qos_profile_sensor_data))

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
