"""One persistent read-only ROS node, throttled to 10Hz per UI topic."""
import json
import os
import sys
import threading
import time


def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from rosidl_runtime_py.convert import message_to_ordereddict

    rclpy.init()
    node=rclpy.create_node('quanta_console_cached_telemetry')
    stop=threading.Event();last={};subscriptions=[]
    def receive(topic,message):
        now=time.monotonic()
        if now-last.get(topic,0)<.1:return
        last[topic]=now
        print(json.dumps({'topic':topic,'stamp':message.header.stamp.sec+message.header.stamp.nanosec/1e9,
                          'message':message_to_ordereddict(message)}),flush=True)
    topics={'/head/joint_states':JointState,'/lift/joint_states':JointState,'/odom':Odometry}
    for side in ('left','right'):
        topics['/'+side+'_arm/joint_states']=JointState
        topics['/'+side+'_gripper/joint_states']=JointState
        topics['/'+side+'_arm/end_pose']=PoseStamped
    for topic,kind in topics.items():
        subscriptions.append(node.create_subscription(kind,topic,
            lambda message,topic=topic:receive(topic,message),qos_profile_sensor_data))
    def parent():
        os.read(sys.stdin.fileno(),1);stop.set()
    threading.Thread(target=parent,daemon=True).start()
    try:
        while not stop.is_set():rclpy.spin_once(node,timeout_sec=.1)
    finally:
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
