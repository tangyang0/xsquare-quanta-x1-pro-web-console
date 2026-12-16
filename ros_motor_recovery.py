"""Vendor-wide recovery only on an explicit recover argument; default is read-only."""
import json
import os
import select
import sys
import time
import rclpy
from std_srvs.srv import Trigger
from x2robot_msgs.msg import RobotArmState

rclpy.init()
node=rclpy.create_node('quanta_console_motor_recovery')
latest=None
received=0

def receive(message):
    global latest,received
    latest={'state':message.robot_state,'error':message.error_msg,'mode':message.current_control_mode}
    received=time.monotonic()

subscription=node.create_subscription(RobotArmState,'/robot_state',receive,10)

def check_cancel():
    # Parent closes stdin on disconnect/timeout; explicit stop writes a byte.
    try:
        fd=sys.stdin.fileno()
        ready=select.select([fd],[],[],0)[0]
    except (OSError,ValueError,AttributeError):return
    if ready:
        os.read(fd,1024)
        raise RuntimeError('原厂整机恢复已取消，保持急停锁定')

try:
    action=sys.argv[1:]
    if action not in ([],['recover'],['application-recover']):raise ValueError('Invalid recovery request')
    if action==['application-recover']:
        from protocol.srv import TaskOperation
        from protocol.msg import TaskInfo, EnumTaskType, EnumTaskOptType, EmergencyStopInfo
        task=None
        task_received=0
        def receive_task(message):
            global task,task_received
            task=message;task_received=time.monotonic()
        task_subscription=node.create_subscription(TaskInfo,'/application/task_info',receive_task,10)
        deadline=time.monotonic()+3
        while task is None and time.monotonic()<deadline:
            check_cancel();rclpy.spin_once(node,timeout_sec=.1)
        if task is None:raise RuntimeError('原厂急停任务信息不可用，未请求退出')
        if task.type==EnumTaskType.TASK_TYPE_EMERGENCY_STOP:
            origin=task.emergency_stop_info
            if origin.type!=EmergencyStopInfo.TYPE_SOFT or origin.source not in (EmergencyStopInfo.SOURCE_UNSPECIFIED,EmergencyStopInfo.SOURCE_UI,EmergencyStopInfo.SOURCE_APP):
                raise RuntimeError('实体或无线急停尚未解除，请先在现场释放；网页不会替代现场释放')
            client=node.create_client(TaskOperation,'/application/request/task_operation')
            try:
                deadline=time.monotonic()+3
                while not client.wait_for_service(timeout_sec=.1):
                    check_cancel()
                    if time.monotonic()>deadline:raise RuntimeError('原厂急停任务退出服务不可用')
                check_cancel()
                request=TaskOperation.Request()
                request.operation_type=EnumTaskOptType.TASK_OPERATION_TYPE_STOP
                request.task_type=EnumTaskType.TASK_TYPE_EMERGENCY_STOP
                # SDK 1.0.2 emits SOURCE_UNSPECIFIED on stop, but the application
                # rejects that value on release. Identify this caller as APP;
                # hardware/wireless sources were explicitly rejected above.
                request.task_operation_request.emergency_stop_request.source=EmergencyStopInfo.SOURCE_APP if origin.source==EmergencyStopInfo.SOURCE_UNSPECIFIED else origin.source
                request.task_operation_request.need_homing=False
                request.is_from_remote=False
                future=client.call_async(request)
                deadline=time.monotonic()+20
                cancelled=False
                while not future.done() and time.monotonic()<deadline:
                    try:check_cancel()
                    except RuntimeError:cancelled=True
                    rclpy.spin_once(node,timeout_sec=.1)
                if cancelled:raise RuntimeError('原厂急停任务退出已取消，保持急停锁定')
                check_cancel()
                if not future.done() or future.exception():raise RuntimeError('原厂急停任务退出超时，结果未确认')
                response=future.result()
                if not response.res:raise RuntimeError('原厂拒绝退出急停任务，错误码：'+str(response.error_code)+'；'+response.message)
            finally:node.destroy_client(client)
            # Acceptance does not prove the EmergencyStopTask has finished.
            task=None;task_received=0
            deadline=time.monotonic()+15
            while time.monotonic()<deadline:
                check_cancel();rclpy.spin_once(node,timeout_sec=.1)
                if task is not None and time.monotonic()-task_received<.5 and task.type!=EnumTaskType.TASK_TYPE_EMERGENCY_STOP:break
            if task is None or time.monotonic()-task_received>=.5 or task.type==EnumTaskType.TASK_TYPE_EMERGENCY_STOP:
                raise RuntimeError('原厂已受理退出，但急停任务尚未结束，保持锁定')
        latest=None;received=0
    elif action:
        # Same reset -> init sequence as vendor ManagerComponent::SafetyControllerRecover.
        # Do not call the legacy gripper services or the global hardware_enabled wrapper.
        for name in ('reset','init'):
            check_cancel()
            client=node.create_client(Trigger,'/safety_controller/'+name)
            try:
                deadline=time.monotonic()+3
                while not client.wait_for_service(timeout_sec=.1):
                    check_cancel()
                    if time.monotonic()>deadline:raise RuntimeError('原厂安全控制器 '+name+' 服务不可用')
                check_cancel()
                future=client.call_async(Trigger.Request())
                deadline=time.monotonic()+10
                while not future.done() and time.monotonic()<deadline:
                    check_cancel()
                    rclpy.spin_once(node,timeout_sec=.1)
                check_cancel()
                if not future.done() or future.exception():raise RuntimeError('原厂安全控制器 '+name+' 超时')
                response=future.result()
                if not response.success:raise RuntimeError('原厂安全控制器 '+name+' 拒绝：'+response.message)
            finally:node.destroy_client(client)
        # A successful RPC is insufficient: wait for a new working state.
        latest=None;received=0
    deadline=time.monotonic()+(12 if action else 3)
    while time.monotonic()<deadline:
        if action:check_cancel()
        rclpy.spin_once(node,timeout_sec=.1)
        if latest and time.monotonic()-received<.5 and (not action or (latest['state']==0 and not latest['error'])):break
    if latest is None or time.monotonic()-received>=.5:raise RuntimeError('原厂电机状态读取失败')
    if action and (latest['state']!=0 or latest['error']):raise RuntimeError('原厂恢复未到工作状态：'+str(latest))
    print(json.dumps({'recovered':bool(action),'application_recovered':action==['application-recover'],'safety':latest}),flush=True)
except Exception as exc:
    print(json.dumps({'error':str(exc)}),flush=True);sys.exit(1)
finally:
    node.destroy_node();rclpy.shutdown()
