"""Read controller_manager state only; this helper never switches controllers."""
import json
import rclpy
from rclpy.node import Node
from controller_manager_msgs.srv import ListControllers
rclpy.init()
node=Node('quanta_console_controller_status')
try:
    client=node.create_client(ListControllers,'/controller_manager/list_controllers')
    if not client.wait_for_service(timeout_sec=3):raise RuntimeError('controller_manager未响应')
    future=client.call_async(ListControllers.Request())
    rclpy.spin_until_future_complete(node,future,timeout_sec=3)
    if not future.done() or future.exception():raise RuntimeError('读取实际控制器状态超时')
    print(json.dumps({v.name:v.state for v in future.result().controller}),flush=True)
finally:
    node.destroy_node();rclpy.shutdown()
