"""Persistent read-only controller and MoveIt clients in the SDK container."""
import json
import sys
import rclpy
from rclpy.node import Node
from controller_manager_msgs.srv import ListControllers
from moveit_msgs.srv import GetStateValidity


def read(node, client, request, timeout):
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done() or future.exception():
        raise RuntimeError('ROS 服务检查超时')
    return future.result()


def check(node, validity, controllers, data):
    if data['kind'] == 'controllers':
        if not controllers.wait_for_service(timeout_sec=3):
            raise RuntimeError('controller_manager 未响应')
        result = read(node, controllers, ListControllers.Request(), 3)
        return {'states': {v.name:v.state for v in result.controller}}
    if data['kind'] != 'scene' or not data['samples']:
        raise ValueError('无效的轨迹检查请求')
    if not validity.wait_for_service(timeout_sec=2):
        raise RuntimeError('MoveIt 状态检查服务不可用')
    req = GetStateValidity.Request()
    req.robot_state.is_diff = True
    joints = req.robot_state.joint_state
    joints.name = data['names']
    for i, positions in enumerate(data['samples']):
        joints.position = positions + data['other']
        result = read(node, validity, req, 1)
        if not result.valid:
            pairs = [(p.contact_body_1,p.contact_body_2) for p in result.contacts[:3]]
            return {'error':f'MoveIt 路径检查未通过，采样点 {i}，接触 {pairs}'}
    return {'checked':len(data['samples'])}


def main():
    rclpy.init()
    node = Node('quanta_pose_path_check')
    try:
        validity = node.create_client(GetStateValidity, '/check_state_validity')
        controllers = node.create_client(ListControllers, '/controller_manager/list_controllers')
        for line in sys.stdin:
            data = json.loads(line)
            try:
                result = check(node, validity, controllers, data)
            except Exception as exc:
                result = {'error':str(exc)}
            print(json.dumps(dict(result,tag=data['tag'])),flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
