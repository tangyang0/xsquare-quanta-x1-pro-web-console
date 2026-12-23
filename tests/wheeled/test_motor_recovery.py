"""Exercise the container helper itself against ROS service responses."""
import contextlib
import io
import json
from pathlib import Path
import runpy
import sys
import types
import unittest
from unittest.mock import patch

class RecoveryHelperTests(unittest.TestCase):
    def run_helper(self, action, refuse=None, state=0, cancel_after_reset=False, source=0, hard=False, task_finishes=True):
        calls=[];callbacks={};clock=[100.];self.last_requests=[]
        node=types.SimpleNamespace(stopped=False)
        node.create_subscription=lambda cls,topic,callback,qos:callbacks.__setitem__(topic,callback)
        def create_client(cls,name):
            calls.append(name)
            response=types.SimpleNamespace(success=name!=refuse,res=name!=refuse,error_code=2 if name==refuse else 0,message='rejected' if name==refuse else '')
            def call(request):
                self.last_requests.append(request)
                if name=='/application/request/task_operation' and response.res:node.stopped=True
                return types.SimpleNamespace(done=lambda:True,exception=lambda:None,result=lambda:response)
            return types.SimpleNamespace(wait_for_service=lambda **kw:True,call_async=call)
        node.create_client=create_client;node.destroy_client=lambda c:None;node.destroy_node=lambda:None
        ros=types.ModuleType('rclpy');ros.init=lambda:None;ros.shutdown=lambda:None;ros.create_node=lambda name:node
        def spin(*args,**kwargs):
            clock[0]+=.1
            for topic,receive in callbacks.items():
                if topic=='/robot_state':receive(types.SimpleNamespace(robot_state=state,error_msg='',current_control_mode=0))
                else:receive(types.SimpleNamespace(type=0 if node.stopped and task_finishes else 15,emergency_stop_info=types.SimpleNamespace(source=source,type=2 if hard else 1)))
        ros.spin_once=spin
        services=types.ModuleType('std_srvs.srv');services.Trigger=types.SimpleNamespace(Request=lambda:object())
        protocol=types.ModuleType('protocol.srv')
        protocol.TaskOperation=types.SimpleNamespace(Request=lambda:types.SimpleNamespace(task_operation_request=types.SimpleNamespace(emergency_stop_request=types.SimpleNamespace())))
        enums=types.ModuleType('protocol.msg');enums.TaskInfo=object
        enums.EnumTaskType=types.SimpleNamespace(TASK_TYPE_EMERGENCY_STOP=15)
        enums.EnumTaskOptType=types.SimpleNamespace(TASK_OPERATION_TYPE_STOP=2)
        enums.EmergencyStopInfo=types.SimpleNamespace(TYPE_SOFT=1,SOURCE_UNSPECIFIED=0,SOURCE_UI=1,SOURCE_APP=2)
        messages=types.ModuleType('x2robot_msgs.msg');messages.RobotArmState=object
        output=io.StringIO();exit_code=0
        stdin=types.SimpleNamespace(fileno=lambda:0) if cancel_after_reset else io.StringIO()
        with patch.dict(sys.modules,{'rclpy':ros,'std_srvs.srv':services,'x2robot_msgs.msg':messages,'protocol.srv':protocol,'protocol.msg':enums}),patch.object(sys,'argv',['helper',*action]),patch.object(sys,'stdin',stdin),patch('time.monotonic',side_effect=lambda:clock[0]),patch('select.select',side_effect=lambda *a:([0] if cancel_after_reset and calls else [],[],[])),patch('os.read',return_value=b'cancel\n'),contextlib.redirect_stdout(output):
            try:runpy.run_path(str(Path(__file__).resolve().parents[2]/'src/robots/wheeled/ros_motor_recovery.py'))
            except SystemExit as exc:exit_code=exc.code
        return calls,exit_code,json.loads(output.getvalue().splitlines()[-1])
    def test_status_never_calls_a_service(self):
        calls,code,result=self.run_helper([],state=7)
        self.assertEqual(calls,[]);self.assertEqual(code,0)
        self.assertFalse(result['recovered']);self.assertEqual(result['safety']['state'],7)
    def test_recovery_uses_safety_reset_and_init_without_gripper_dependency(self):
        calls,code,result=self.run_helper(['recover'])
        self.assertEqual(calls,['/safety_controller/reset','/safety_controller/init'])
        self.assertEqual(code,0);self.assertTrue(result['recovered'])
    def test_reset_rejection_stops_before_init_and_does_not_report_success(self):
        calls,code,result=self.run_helper(['recover'],refuse='/safety_controller/reset')
        self.assertEqual(calls,['/safety_controller/reset']);self.assertEqual(code,1)
        self.assertIn('拒绝',result['error'])
    def test_init_rejection_is_not_success(self):
        calls,code,result=self.run_helper(['recover'],refuse='/safety_controller/init')
        self.assertEqual(code,1);self.assertIn('拒绝',result['error'])
    def test_cancel_prevents_init(self):
        calls,code,result=self.run_helper(['recover'],cancel_after_reset=True)
        self.assertNotIn('/safety_controller/init',calls)
        self.assertEqual(code,1);self.assertIn('取消',result['error'])
    def test_application_recovery_does_not_repeat_native_reset_init(self):
        calls,code,result=self.run_helper(['application-recover'])
        self.assertEqual(calls,['/application/request/task_operation'])
        self.assertEqual(code,0);self.assertTrue(result['application_recovered'])
        self.assertEqual(result['safety']['state'],0)
    def test_application_refusal_preserves_error_code(self):
        calls,code,result=self.run_helper(['application-recover'],refuse='/application/request/task_operation')
        self.assertEqual(code,1);self.assertIn('错误码：2',result['error'])
    def test_application_requests_stop_for_matching_soft_emergency_without_homing(self):
        calls,code,result=self.run_helper(['application-recover'],source=2)
        self.assertEqual(code,0)
        request=self.last_requests[0]
        self.assertEqual((request.operation_type,request.task_type),(2,15))
        self.assertEqual(request.task_operation_request.emergency_stop_request.source,2)
        self.assertFalse(request.task_operation_request.need_homing)
    def test_legacy_unspecified_soft_stop_is_released_as_application(self):
        calls,code,result=self.run_helper(['application-recover'],source=0)
        self.assertEqual(code,0)
        self.assertEqual(self.last_requests[0].task_operation_request.emergency_stop_request.source,2)
    def test_hardware_and_wireless_emergency_must_be_released_on_site(self):
        for source,hard in ((3,True),(4,False)):
            calls,code,result=self.run_helper(['application-recover'],source=source,hard=hard)
            self.assertEqual(calls,[]);self.assertEqual(code,1)
            self.assertIn('现场',result['error'])
    def test_service_acceptance_without_task_exit_is_not_success(self):
        calls,code,result=self.run_helper(['application-recover'],task_finishes=False)
        self.assertEqual(code,1)
        self.assertIn('急停任务尚未结束',result['error'])
