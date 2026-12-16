"""Read-only MoveIt planning-scene check, run in the SDK container."""
import json
import sys
import rclpy
from rclpy.node import Node
from moveit_msgs.srv import GetStateValidity


def main():
    data = json.load(sys.stdin)
    rclpy.init()
    node = Node('quanta_pose_path_check')
    try:
        client = node.create_client(GetStateValidity, '/check_state_validity')
        if not client.wait_for_service(timeout_sec=2):
            raise RuntimeError('MoveIt 状态检查服务不可用')
        req = GetStateValidity.Request()
        req.robot_state.is_diff = True
        joints = req.robot_state.joint_state
        joints.name = data['names']
        for i, positions in enumerate(data['samples']):
            joints.position = positions + data['other']
            future = client.call_async(req)
            rclpy.spin_until_future_complete(node, future, timeout_sec=1)
            if not future.done() or future.exception():
                raise RuntimeError('MoveIt 路径检查超时')
            result = future.result()
            if not result.valid:
                pairs = [(p.contact_body_1,p.contact_body_2) for p in result.contacts[:3]]
                print(json.dumps(dict(error='MoveIt 路径检查未通过', sample=i, contacts=pairs)))
                return
        print(json.dumps(dict(checked=len(data['samples']))))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
