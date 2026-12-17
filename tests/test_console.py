import copy
import math
import os
import numpy as np
import json
from pathlib import Path
import tempfile
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch
from fastapi.testclient import TestClient
import control
import server
from sdk import RobotSDK

BASE=Path(__file__).resolve().parents[1]

class FakeSDK:
    readonly=staticmethod(RobotSDK.readonly)
    def __init__(self):
        keys=['System/SetWorkMode','State/HeartBeat','System/GetDynamicInfo','RobotControl/GetManipulatorControlMode',
              'RobotControl/SetManipulatorControlMode','LiftController/GetLiftPosition','LiftController/SetLiftPosition',
              'HeadController/GetPose','HeadController/SetPose','ChassisController/GetOdometry','ChassisController/GetControlMode',
              'ChassisController/SetControlMode','Navigation/SetNavigationMode','Navigation/CancelNavigation',
              'ChassisController/SetVelocity','RobotControl/EmergencyStop','RobotControl/RecoverEmergencyStop','RobotControl/Homing',
              'RobotStatus/GetRobotStatus']
        self.methods={k:SimpleNamespace(server_streaming=False,client_streaming=False) for k in keys}
        self.calls=[];self.height=.5;self.mode=1;self.q={'left':[0.]*6,'right':[0.]*6}
    def invoke(self,key,data=None,timeout=None):
        self.calls.append((time.monotonic(),key,copy.deepcopy(data)))
        if key.endswith('/SetJointPositions'):
            self.q['left' if key.startswith('Left') else 'right']=list(data['positions'])
        if key=='State/HeartBeat':return {'success':True}
        if key=='LiftController/GetLiftPosition':return {'position':self.height-getattr(self,'lift_residual',0)}
        if key=='LiftController/SetLiftPosition':self.height=data['position']
        if key.endswith('/GetEndPose'):
            now=time.time();side='left' if key.startswith('Left') else 'right'
            return {'header':{'stamp':{'sec':int(now),'nanosec':int((now%1)*1e9)},'frame_id':side+'_arm_neutral'},'pose':{'position':{'x':0.,'y':0.,'z':0.},'orientation':{'x':0.,'y':0.,'z':0.,'w':1.}}}
        if key=='HeadController/GetPose':return {'yaw':0.,'pitch':0.}
        if key=='RobotControl/GetManipulatorControlMode':return {'mode':self.mode}
        if key=='RobotControl/SetManipulatorControlMode':self.mode=data['mode']
        if key=='RobotStatus/GetRobotStatus':
            return {'json':json.dumps({
                'safety':{'emergency_stop_active':getattr(self,'emergency',False)},
                'execution':{'operation_mode':getattr(self,'operation_mode','sdk')},
            })}
        return {'is_success':True,'error_code':0}
    def close(self):pass
    def catalog(self):return []

class ConsoleTests(unittest.TestCase):
    def setUp(self):
        self.directory=tempfile.TemporaryDirectory();root=Path(self.directory.name)
        (root/'hardware.json').write_text((BASE/'hardware.json').read_text())
        self.patch=patch('control.ROOT',root);self.patch.start()
        self.homepatch=patch('control.Path.home',return_value=root);self.homepatch.start()
        self.sdk=FakeSDK()
        self.controllerspatch=patch('control.controller_snapshot',side_effect=lambda force=False:{'left_arm_joint_controller':'active' if self.sdk.mode==1 else 'inactive','right_arm_joint_controller':'active' if self.sdk.mode==1 else 'inactive','full_wbc_controller':'active' if self.sdk.mode==0 else 'inactive','lift_absolute_movej_controller':'active','left_gripper_controller':'active','right_gripper_controller':'active'})
        self.trajectory_calls=[]
        def trajectory(target,speed,stop,update):
            self.trajectory_calls.append((target,speed))
            if stop.wait(.2):return {'event':'finished','cancelled':True}
            self.sdk.height=target
            actual=target-getattr(self.sdk,'lift_residual',0)
            return {'event':'finished','actual':actual,'target':target,'residual_mm':(target-actual)*1000,
                    'progress':1.,'phase':'command_sent'}
        self.trajectorypatch=patch('control.run_lift_trajectory',side_effect=trajectory)
        self.trajectorypatch.start()
        mapping={'lift':'LiftController/GetLiftPosition','head':'HeadController/GetPose','odom':'ChassisController/GetOdometry',
                 'left_joints':'LeftArmController/GetJointStates','right_joints':'RightArmController/GetJointStates',
                 'left_pose':'LeftArmController/GetEndPose','right_pose':'RightArmController/GetEndPose',
                 'left_grip':'LeftGripperController/GetPosition','right_grip':'RightGripperController/GetPosition'}
        self.telemetrypatch=patch('control.Telemetry',return_value=SimpleNamespace(
            read=lambda name:self.sdk.invoke(mapping[name]),close=lambda:None))
        self.telemetrypatch.start()
        self.controllerspatch.start();self.console=control.Console(self.sdk)
        server.console=self.console
        self.client=TestClient(server.app)
    def tearDown(self):
        self.console.close();self.telemetrypatch.stop();self.trajectorypatch.stop();self.controllerspatch.stop();self.patch.stop();self.homepatch.stop();self.directory.cleanup()
    def claim(self):
        result=self.client.post('/api/control/acquire',json={})
        self.assertEqual(result.status_code,200,result.text)
        return {'x-control-token':result.json()['token']}
    def test_claim_prewarms_feedback_without_waiting(self):
        self.console.prewarm_feedback=True
        with patch('native_feedback.Feedback') as create:
            worker=create.return_value
            worker.error=None
            self.claim()
            create.assert_called_once()
            worker.read.assert_not_called()
            self.assertIs(self.console.native_feedback(),worker)
            create.assert_called_once()
            self.console.release()
            worker.close.assert_called_once()
            self.assertIsNone(self.console.feedback)

    def test_recovery_only_claim_skips_prewarm(self):
        self.console.prewarm_feedback=True
        self.sdk.emergency=True
        with patch('native_feedback.Feedback') as create:
            self.claim()
            create.assert_not_called()

    def test_feedback_start_failure_retries_on_demand(self):
        self.console.prewarm_feedback=True
        with patch('native_feedback.Feedback',side_effect=OSError('unavailable')):
            self.claim()
        with patch('native_feedback.Feedback') as create:
            self.assertIs(self.console.native_feedback(),create.return_value)

    def test_failed_feedback_worker_is_replaced(self):
        self.console.prewarm_feedback=True
        with patch('native_feedback.Feedback') as create:
            self.claim()
            failed=create.return_value
            failed.error=RuntimeError('worker exited')
        with patch('native_feedback.Feedback') as retry:
            self.assertIs(self.console.native_feedback(),retry.return_value)
            failed.close.assert_called_once()

    def test_startup_is_readonly(self):
        time.sleep(.05)
        self.assertFalse(any(not self.sdk.readonly(key) for _,key,_ in self.sdk.calls))
        self.assertEqual(self.sdk.calls,[])
    def test_ui_cache_failure_never_retries_sdk_arm_reads(self):
        with patch.object(self.console,'_cached_telemetry',side_effect=RuntimeError('stale cache')):
            self.client.get('/api/status?page=arms')
            until=time.monotonic()+2
            while 'left_joints' not in self.console.state.get('errors',{}) and time.monotonic()<until:time.sleep(.01)
            self.assertIn('left_joints',self.console.state['errors'])
        self.assertFalse(any(k.startswith(('LeftArmController/','RightArmController/','LeftGripperController/','RightGripperController/')) for _,k,_ in self.sdk.calls))

    def test_foreign_arm_lock_suppresses_ui_cache_reads(self):
        with patch.object(self.console,'_arm_read_poll_block_reason',return_value='external owner'), \
             patch.object(self.console,'_cached_telemetry') as cached:
            self.client.get('/api/status?page=arms')
            until=time.monotonic()+2
            while not self.console.state.get('arm_poll_paused') and time.monotonic()<until:time.sleep(.01)
            self.assertTrue(self.console.state.get('arm_poll_paused'))
            self.assertEqual(len(self.console.state['skipped_readings']),6)
            cached.assert_not_called()

    def test_post_origin_and_auth_guards(self):
        r=self.client.post('/api/lift',json={'target':.4})
        self.assertEqual(r.status_code,403)
        r=self.client.post('/api/estop',json={},headers={'origin':'http://unrelated.invalid'})
        self.assertEqual(r.status_code,403)
        self.assertFalse(any(key.endswith('EmergencyStop') for _,key,_ in self.sdk.calls))
    def test_claim_prepares_vendor_joint_mode_without_motion_targets(self):
        self.sdk.mode=0
        self.claim()
        calls=[key for _,key,_ in self.sdk.calls]
        self.assertLess(calls.index('System/SetWorkMode'),calls.index('RobotControl/SetManipulatorControlMode'))
        self.assertEqual(self.sdk.mode,1)
        self.assertFalse(any(key.endswith(('/SetJointPositions','/SetLiftPosition','/SetPosition','/Homing')) for key in calls))
        self.assertTrue(any(event['kind']=='control_prepared' for event in self.console.events))

    def test_claim_keeps_sdk_heartbeat_running_during_controller_preparation(self):
        prepare=self.console.set_manipulator_mode
        def slow_prepare(mode, **kwargs):
            deadline=time.monotonic()+2
            while sum(key=='State/HeartBeat' for _,key,_ in self.sdk.calls)<2:
                self.assertLess(time.monotonic(),deadline,'SDK heartbeat blocked by claim lock')
                time.sleep(.02)
            return prepare(mode, **kwargs)
        with patch.object(self.console,'set_manipulator_mode',side_effect=slow_prepare):
            self.claim()

    def test_claim_rejects_stopped_sdk_even_with_active_controllers(self):
        self.sdk.operation_mode='idle'
        response=self.client.post('/api/control/acquire',json={})
        self.assertEqual(response.status_code,409,response.text)
        self.assertIn('SDK 模式',response.json()['detail'])
        self.assertIsNone(self.console.owner)
        self.assertIsNone(self.console.filelock)

    def test_claim_missing_auxiliary_controller_fails_and_releases_lock(self):
        states={'left_arm_joint_controller':'active','right_arm_joint_controller':'active',
                'left_gripper_controller':'active','right_gripper_controller':'active'}
        with patch('control.controller_snapshot',return_value=states):
            result=self.client.post('/api/control/acquire',json={})
        self.assertEqual(result.status_code,409,result.text)
        self.assertIn('lift_absolute_movej_controller',result.json()['detail'])
        self.assertIsNone(self.console.owner)
        self.assertIsNone(self.console.filelock)
        self.assertEqual((Path(self.directory.name)/'.dreamlabs/arms.lock').read_text(),'')
        self.assertFalse(any(event['kind']=='control_acquired' for event in self.console.events))

    def test_estop_claim_establishes_recovery_session_without_preparing_motion(self):
        self.sdk.emergency=True
        with patch('control.controller_snapshot',side_effect=RuntimeError('controllers inactive')):
            headers=self.claim()
        self.assertTrue(self.console.recovery_only)
        self.assertTrue(self.console.estopped)
        self.console.require(headers['x-control-token'],allow_estop=True)
        keys=[key for _,key,_ in self.sdk.calls]
        self.assertNotIn('System/SetWorkMode',keys)
        self.assertNotIn('RobotControl/SetManipulatorControlMode',keys)
        self.assertEqual(self.client.post('/api/lift',json={'target':.4},headers=headers).status_code,409)
        # Even once vendor recovery succeeds, normal control needs preparation.
        self.sdk.emergency=False
        with self.console.lock:
            self.console.state['readings']['health']={'safety':{'emergency_stop_active':False}}
            self.console.estopped=False
        self.assertEqual(self.client.post('/api/lift',json={'target':.4},headers=headers).status_code,409)
        self.assertEqual(self.client.post('/api/control/release',json={},headers=headers).status_code,200)
        self.claim()
        self.assertFalse(self.console.recovery_only)
        self.assertTrue(any(key=='System/SetWorkMode' for _,key,_ in self.sdk.calls))

    def test_recovery_claim_still_honors_shared_lock(self):
        import subprocess,sys
        self.sdk.emergency=True
        path=Path(self.directory.name)/'.dreamlabs/arms.lock';path.parent.mkdir(exist_ok=True)
        with subprocess.Popen([sys.executable,'-c','import fcntl,sys; f=open(sys.argv[1],"a+"); fcntl.flock(f,fcntl.LOCK_EX); print("ready",flush=True); sys.stdin.read()',str(path)],stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True) as holder:
            self.assertEqual(holder.stdout.readline().strip(),'ready')
            response=self.client.post('/api/control/acquire',json={})
            self.assertEqual(response.status_code,409)
            self.assertIsNone(self.console.owner)
            holder.stdin.close();holder.wait(timeout=2)

    def test_claim_accepts_native_lift_controller_after_previous_trajectory(self):
        states={'left_arm_joint_controller':'active','right_arm_joint_controller':'active',
                'left_gripper_controller':'active','right_gripper_controller':'active',
                'lift_absolute_movej_controller':'inactive','lift_joint_trajectory_controller':'active'}
        with patch('control.controller_snapshot',return_value=states):
            self.claim()
        self.assertIsNotNone(self.console.owner)

    def test_software_stop_recheck_is_readonly_and_requires_owner(self):
        with patch('server.motor_recovery') as read:
            self.assertEqual(self.client.post('/api/control/recheck',json={}).status_code,403)
            read.assert_not_called()
        headers=self.claim();self.console.estopped=True
        self.console.state.update(connected=True,sample_time=time.time(),readings={'health':{'safety':{'emergency_stop_active':False}}})
        before=len(self.sdk.calls)
        with patch('server.motor_recovery',return_value={'safety':{'state':0,'error':''}}) as read:
            result=self.client.post('/api/control/recheck',json={},headers=headers)
        self.assertEqual(result.status_code,200,result.text)
        self.assertFalse(self.console.estopped)
        self.assertFalse(result.json()['motion_sent'])
        read.assert_called_once_with()
        self.assertFalse(any(k in ('RobotControl/RecoverEmergencyStop','LiftController/SetLiftPosition','RobotControl/Homing') for _,k,_ in self.sdk.calls[before:]))

    def test_software_stop_recheck_preserves_lock_for_fault_stale_or_running_job(self):
        headers=self.claim()
        # Keep deliberately injected stale/faulted snapshots stable for this endpoint test.
        self.console.stop.set();self.console._poll_wakeup.set()
        for thread in self.console.threads:thread.join(timeout=2)
        for hardware_stop,age,robot_state,running in ((True,0,0,False),(False,5,0,False),(False,0,7,False),(False,0,0,True)):
            self.console.estopped=True
            self.console.state.update(connected=True,sample_time=time.time()-age,readings={'health':{'safety':{'emergency_stop_active':hardware_stop}}})
            self.console.job={'state':'running'} if running else None
            try:
                with patch('server.motor_recovery',return_value={'safety':{'state':robot_state,'error':''}}):
                    result=self.client.post('/api/control/recheck',json={},headers=headers)
                self.assertEqual(result.status_code,409,result.text)
                self.assertTrue(self.console.estopped)
            finally:self.console.job=None

    def test_exclusive_control_without_pin(self):
        self.claim()
        self.assertEqual(self.client.post('/api/control/acquire',json={}).status_code,409)
    def test_drive_watchdog_sends_zero_after_input_loss(self):
        headers=self.claim()
        self.assertEqual(self.client.post('/api/drive/enable',json={},headers=headers).status_code,200)
        self.assertEqual(self.client.post('/api/drive',json={'x':.1,'yaw':0},headers=headers).status_code,200)
        time.sleep(.48)
        velocities=[(t,d) for t,k,d in self.sdk.calls if k=='ChassisController/SetVelocity']
        self.assertTrue(any(d['vel_x']>.05 for _,d in velocities))
        self.assertEqual(velocities[-1][1]['vel_x'],0)
        first=velocities[0][0];last=velocities[-1][0]
        self.assertLess(last-first,.45)
    def test_drive_zero_clears_active_command_without_restarting_watchdog(self):
        headers=self.claim()
        self.client.post('/api/drive/enable',json={},headers=headers)
        self.client.post('/api/drive',json={'x':.1},headers=headers)
        response=self.client.post('/api/drive',json={'x':0,'yaw':0},headers=headers)
        self.assertEqual(response.status_code,200,response.text)
        self.assertFalse(self.console.drive['active'])
        calls=[data for _,key,data in self.sdk.calls if key=='ChassisController/SetVelocity']
        self.assertEqual(calls[-1],{'vel_x':0.,'vel_y':0.,'vel_yaw':0.})

    def test_inactive_lift_and_gripper_reject_before_sending_targets(self):
        headers=self.claim()
        with patch('control.controller_snapshot',return_value={}):
            for endpoint,body in (('/api/lift',{'target':.4}),('/api/gripper',{'side':'right','target':1.0})):
                result=self.client.post(endpoint,json=body,headers=headers)
                self.assertEqual(result.status_code,409,result.text)
                self.assertIn('控制器未激活',result.json()['detail'])
        self.assertFalse(any(key in ('LiftController/SetLiftPosition','RightGripperController/SetPosition') for _,key,_ in self.sdk.calls))

    def test_lift_validation_and_bounded_job(self):
        headers=self.claim()
        self.assertEqual(self.client.post('/api/lift',json={'target':.9},headers=headers).status_code,400)
        self.assertEqual(self.client.post('/api/lift',json={'target':.498,'speed':.015},headers=headers).status_code,200)
        self.console.job['thread'].join(timeout=2)
        self.assertEqual(self.console.job['state'],'succeeded',self.console.job)
        self.assertAlmostEqual(self.sdk.height,.498)
        self.assertEqual(self.trajectory_calls,[(.498,.015)])
        self.assertFalse(any(k=='LiftController/SetLiftPosition' for _,k,_ in self.sdk.calls))
    def test_lift_accepts_ten_cm_per_second_and_rejects_above_limit(self):
        headers=self.claim()
        for speed in (.1001,float('inf'),float('nan')):
            with self.assertRaises(ValueError):self.console.lift(.48,speed)
        result=self.client.post('/api/lift',json={'target':.48,'speed':.1},headers=headers)
        self.assertEqual(result.status_code,200,result.text)
        self.console.job['thread'].join(timeout=2)
        self.assertEqual(self.console.job['state'],'succeeded',self.console.job)
        self.assertAlmostEqual(self.sdk.height,.48)

    def test_stopping_lift_holds_measured_position(self):
        headers=self.claim()
        self.client.post('/api/lift',json={'target':.3},headers=headers)
        time.sleep(.15)
        self.client.post('/api/stop',json={})
        self.console.job['thread'].join(timeout=2)
        self.assertEqual(self.console.job['state'],'cancelled')
        height=self.sdk.height
        time.sleep(.15)
        self.assertEqual(height,self.sdk.height)
    def test_unconfirmed_native_cancel_requests_emergency_stop(self):
        headers=self.claim()
        with patch('control.run_lift_trajectory',side_effect=control.LiftTrajectoryError('cancel failed',True)):
            self.client.post('/api/lift',json={'target':.4},headers=headers)
            self.console.job['thread'].join(timeout=2)
        self.assertEqual(self.console.job['state'],'failed')
        self.assertTrue(self.console.estopped)
        self.assertTrue(any(k=='RobotControl/EmergencyStop' for _,k,_ in self.sdk.calls))

    def test_release_keeps_lock_if_native_lift_worker_has_not_stopped(self):
        self.claim()
        self.console.job={'kind':'lift','state':'running','stop':threading.Event(),
                          'thread':SimpleNamespace(join=lambda **kw:None,is_alive=lambda:True)}
        try:
            with self.assertRaisesRegex(RuntimeError,'暂不释放控制锁'):
                self.console.release()
            self.assertIsNotNone(self.console.owner)
            self.assertIsNotNone(self.console.filelock)
            self.assertTrue(self.console.estopped)
        finally:
            self.console.job=None

    def test_raw_sdk_cannot_bypass_motion_executor(self):
        headers=self.claim()
        result=self.client.post('/api/rpc',json={'key':'ChassisController/SetVelocity','data':{'vel_x':5}},headers=headers)
        self.assertEqual(result.status_code,400)
        self.assertFalse(any(k=='ChassisController/SetVelocity' and d.get('vel_x')==5 for _,k,d in self.sdk.calls))
    def test_estop_and_recover_work_without_motion_restarting(self):
        headers=self.claim()
        self.assertEqual(self.client.post('/api/estop',json={}).status_code,200)
        self.assertEqual(self.client.post('/api/lift',json={'target':.4},headers=headers).status_code,409)
        self.assertEqual(self.client.post('/api/recover',json={},headers=headers).status_code,200)
        self.assertFalse(self.console.estopped)
        self.assertFalse(any(k=='LiftController/SetLiftPosition' for _,k,_ in self.sdk.calls))
    def test_mode_route_reports_success_and_logs(self):
        headers=self.claim()
        result=self.client.post('/api/mode',json={'kind':'manipulator','value':1},headers=headers)
        self.assertEqual(result.status_code,200,result.text)
        self.assertEqual(self.sdk.mode,1)

    def test_block_cartesian_requests_even_from_old_pages(self):
        headers=self.claim()
        self.sdk.calls.clear()
        result=self.client.post('/api/mode',json={'kind':'manipulator','value':0},headers=headers)
        self.assertEqual(result.status_code,409)
        for side in ('left','right'):
            response=self.client.post('/api/pose',json={'side':side,'xyz':[.008,0,0],'rpy':[0]*3},headers=headers)
            self.assertEqual(response.status_code,409,response.text)
            self.assertIn('非目标臂',response.json()['detail'])
        self.assertFalse(any(k.endswith(('/SetEndPose','/SetManipulatorControlMode')) for _,k,_ in self.sdk.calls))

    def test_missing_feedback_never_sends_hold_pose(self):
        self.claim()
        with patch.object(self.console,'joints',side_effect=RuntimeError('no feedback')):
            self.console.move_pose('right',[.008,0,0],[0]*3)
            self.console.job['thread'].join(timeout=2)
        self.assertEqual(self.console.job['state'],'failed')
        self.assertFalse(any(k.endswith('/SetEndPose') for _,k,_ in self.sdk.calls))
    def test_lease_expiry_releases_hardware_lock(self):
        self.claim();self.console.last_lease-=11
        deadline=time.monotonic()+2
        while self.console.owner and time.monotonic()<deadline:time.sleep(.03)
        self.assertIsNone(self.console.owner)
        self.assertIsNone(self.console.filelock)
    def test_head_degrees_are_converted_and_native_limits_enforced(self):
        headers=self.claim()
        result=self.client.post('/api/head',json={'yaw':.1,'pitch':.1,'speed_deg_s':15},headers=headers)
        self.assertEqual(result.status_code,200,result.text)
        self.console.job['thread'].join(timeout=2)
        self.assertEqual(self.console.job['state'],'succeeded',self.console.job)
        values=[d for _,k,d in self.sdk.calls if k=='HeadController/SetPose'][-1]
        self.assertAlmostEqual(values['yaw'],math.radians(.1))
        self.assertAlmostEqual(values['pitch'],math.radians(.1))
        self.assertEqual(self.client.post('/api/head',json={'yaw':90,'pitch':0},headers=headers).status_code,400)
    def test_stale_sdk_mode_blocks_joint_commands(self):
        headers=self.claim()
        with patch('control.controller_snapshot',return_value={'left_arm_joint_controller':'inactive','right_arm_joint_controller':'inactive'}):
            result=self.client.post('/api/joints',json={'side':'right','targets':[[0]*6],'speed':.02},headers=headers)
        self.assertEqual(result.status_code,409,result.text)
        self.assertIn('实际控制器不一致',result.json()['detail'])
        self.assertFalse(any(k.endswith('SetJointPositions') for _,k,_ in self.sdk.calls))
    def test_reapplying_mode_repairs_stale_enum_via_vendor_sdk(self):
        headers=self.claim();self.sdk.calls.clear()
        with patch('control.controller_snapshot',side_effect=[{'right_arm_joint_controller':'inactive'},{'left_arm_joint_controller':'active','right_arm_joint_controller':'active'}]):
            result=self.client.post('/api/mode',json={'kind':'manipulator','value':1},headers=headers)
        self.assertEqual(result.status_code,200,result.text)
        self.assertTrue(result.json()['repaired'])
        self.assertEqual([d['mode'] for _,k,d in self.sdk.calls if k=='RobotControl/SetManipulatorControlMode'],[1,0,1])
    def test_joint_speed_is_used_and_final_goal_is_sent(self):
        headers=self.claim()
        self.console.joints=lambda side,wait=0:np.array(self.sdk.q[side])
        target=[0,0,0,0,0,math.radians(1)]
        response=self.client.post('/api/joints',json={'side':'right','targets':[target],'speed':math.radians(2)},headers=headers)
        self.assertEqual(response.status_code,200,response.text)
        self.console.job['thread'].join(timeout=3)
        self.assertEqual(self.console.job['state'],'succeeded',self.console.job)
        sent=[(t,d['positions'][5]) for t,k,d in self.sdk.calls if k=='RightArmController/SetJointPositions']
        self.assertAlmostEqual(sent[-1][1],math.radians(1))
        for (ta,a),(tb,b) in zip(sent,sent[1:]):
            self.assertLessEqual(abs(b-a),math.radians(2)*max(0,tb-ta)+.0003)
    def test_joint_initial_wait_and_runtime_feedback_are_distinct(self):
        seen=[]
        names=self.console.hardware['arms']['right']['joint_names']
        self.console.native_feedback=lambda:SimpleNamespace(read=lambda topic,wait: (seen.append(wait) or {'names':names,'positions':[0]*6}))
        self.console.joints('right',wait=5)
        self.console.joints('right')
        self.assertEqual(seen,[5,0])
    def test_normal_joint_residual_does_not_fail_or_replace_target(self):
        headers=self.claim()
        self.console.joints=lambda side,wait=0:np.zeros(6)
        target=[0,0,0,0,0,math.radians(1)]
        result=self.client.post('/api/joints',json={'side':'right','targets':[target],'speed':math.radians(2)},headers=headers)
        self.assertEqual(result.status_code,200,result.text)
        self.console.job['thread'].join(timeout=3)
        self.assertEqual(self.console.job['state'],'succeeded',self.console.job)
        self.assertAlmostEqual(self.console.job['max_error_deg'],1)
        final=[d for _,k,d in self.sdk.calls if k=='RightArmController/SetJointPositions'][-1]
        self.assertAlmostEqual(final['positions'][5],math.radians(1))
        self.assertEqual(self.console.job['phase'],'command_sent')
    def test_normal_lift_residual_keeps_final_target(self):
        headers=self.claim();self.sdk.lift_residual=.006
        result=self.client.post('/api/lift',json={'target':.498,'speed':.015},headers=headers)
        self.assertEqual(result.status_code,200,result.text)
        self.console.job['thread'].join(timeout=3)
        self.assertEqual(self.console.job['state'],'succeeded',self.console.job)
        self.assertAlmostEqual(self.console.job['residual_mm'],6)
        self.assertAlmostEqual(self.sdk.height,.498)
    def test_ik_never_writes_unreachable_path(self):
        self.claim()
        self.console.joints=lambda side,wait=0:np.zeros(6)
        self.console.move_pose('right',[.8,0,0],[0]*3)
        self.console.job['thread'].join(timeout=5)
        self.assertIn('不可达',self.console.job['error'])
        self.assertFalse(any(k.endswith(('/SetEndPose','/SetJointPositions')) for _,k,_ in self.sdk.calls))

    def pose_request(self,side,headers):
        return self.client.post('/api/pose',json={'side':side,'frame':side+'_arm_neutral',
            'execution':'single_arm_ik','xyz':[.008,0,.005],'rpy':[0,0,0],'speed':.02},headers=headers)

    @patch('pose_path.validate_scene')
    def test_single_arm_ik_both_sides(self,scene):
        headers=self.claim()
        self.console.joints=lambda side,wait=0:np.array(self.sdk.q[side])
        for side in ('right','left'):
            self.sdk.calls.clear()
            response=self.pose_request(side,headers)
            self.assertEqual(response.status_code,200,response.text)
            self.console.job['thread'].join(timeout=3)
            self.assertEqual(self.console.job['state'],'succeeded',self.console.job)
            self.assertLess(self.console.job['residual_mm'],.01)
            self.assertEqual({k for _,k,d in self.sdk.calls if k.endswith(('/SetEndPose','/SetJointPositions'))},
                             {side.title()+'ArmController/SetJointPositions'})
            self.assertEqual(scene.call_args.args[0][0],side+'_arm_joint1')

    @patch('pose_path.validate_scene')
    def test_normal_pose_residual_keeps_final_target(self,scene):
        headers=self.claim()
        self.console.joints=lambda side,wait=0: np.array(self.sdk.q[side])*.98
        result=self.pose_request('right',headers)
        self.assertEqual(result.status_code,200,result.text)
        self.console.job['thread'].join(timeout=3)
        self.assertEqual(self.console.job['state'],'succeeded',self.console.job)
        self.assertGreater(self.console.job['residual_mm'],.01)
        from pose_path import chain
        self.assertAlmostEqual(chain(self.sdk.q['right'])[0][0],.008,places=5)

    def test_scene_rejection_and_stale_frames_never_write(self):
        headers=self.claim()
        self.console.joints=lambda side,wait=0:np.zeros(6)
        with patch('pose_path.validate_scene',side_effect=RuntimeError('collision')):
            self.pose_request('left',headers)
            self.console.job['thread'].join(timeout=3)
        self.assertEqual(self.console.job['error'],'collision')
        response=self.client.post('/api/pose',json={'side':'right','frame':'left_arm_neutral',
                                   'execution':'single_arm_ik'},headers=headers)
        self.assertEqual(response.status_code,409)
        self.assertFalse(any(k.endswith(('/SetEndPose','/SetJointPositions')) for _,k,_ in self.sdk.calls))

    @patch('pose_path.validate_scene')
    def test_other_arm_drift_stops_pose(self,scene):
        headers=self.claim()
        def joints(side,wait=0):
            if side=='left' and self.sdk.q['right'][1]>.001:
                return np.ones(6)*.03
            return np.array(self.sdk.q[side])
        self.console.joints=joints
        self.pose_request('right',headers)
        self.console.job['thread'].join(timeout=3)
        self.assertTrue(self.console.estopped)
        self.assertFalse(any(k.endswith('/SetEndPose') or k=='LeftArmController/SetJointPositions' for _,k,_ in self.sdk.calls))

    @patch('pose_path.validate_scene')
    def test_cancel_pose_only_holds_selected_arm(self,scene):
        headers=self.claim()
        self.console.joints=lambda side,wait=0:np.array(self.sdk.q[side])
        self.pose_request('right',headers)
        deadline=time.monotonic()+2
        while self.sdk.q['right'][1]<.001 and time.monotonic()<deadline:time.sleep(.01)
        self.console.cancel()
        self.console.job['thread'].join(timeout=2)
        self.assertEqual(self.console.job['state'],'cancelled')
        self.assertEqual({k for _,k,d in self.sdk.calls if k.endswith(('/SetEndPose','/SetJointPositions'))},
                         {'RightArmController/SetJointPositions'})

    def test_web_lock_metadata_is_current_and_cleared_on_release(self):
        self.claim()
        path=Path(self.directory.name)/'.dreamlabs/arms.lock'
        self.assertEqual(path.read_text().strip(),f'{os.getpid()} quanta-console web control')
        self.console.release()
        self.assertEqual(path.read_text(),'')
    def test_arm_power_requires_owner_side_bool_and_confirmation(self):
        with patch('server.hardware_operation') as operation:
            self.assertEqual(self.client.post('/api/arms/power',json={'side':'left','enabled':False,'confirmed':True}).status_code,403)
            headers=self.claim()
            for body in ({'side':'both','enabled':True,'confirmed':True},{'side':'left','enabled':'false','confirmed':True},{'side':'left','enabled':False}):
                self.assertEqual(self.client.post('/api/arms/power',json=body,headers=headers).status_code,400)
            operation.assert_not_called()
    def test_arm_power_scopes_to_requested_side_and_reserves_job_slot(self):
        headers=self.claim()
        self.console.native_feedback=lambda:SimpleNamespace(read=lambda *a,**k:{'velocities':[0]*6})
        for side,enabled in [('left',False),('right',False)]:
            with patch('server.hardware_operation',return_value={'side':side,'enabled':enabled}) as operation:
                result=self.client.post('/api/arms/power',json={'side':side,'enabled':enabled,'confirmed':True},headers=headers)
                self.assertEqual(result.status_code,200,result.text)
                self.console.job['thread'].join(timeout=2)
                self.assertEqual(self.console.job['state'],'succeeded',self.console.job)
                operation.assert_called_once_with(side,enabled)
    def test_arm_power_does_not_change_hardware_while_moving(self):
        headers=self.claim()
        self.console.native_feedback=lambda:SimpleNamespace(read=lambda *a,**k:{'velocities':[.2]*6})
        with patch('server.hardware_operation') as operation:
            self.client.post('/api/arms/power',json={'side':'left','enabled':False,'confirmed':True},headers=headers)
            self.console.job['thread'].join(timeout=2)
            self.assertEqual(self.console.job['state'],'failed')
            operation.assert_not_called()
    def test_arm_power_rejected_during_an_existing_job(self):
        headers=self.claim()
        self.console.start_job('test',lambda job:job['stop'].wait(2))
        with patch('server.hardware_operation') as operation:
            response=self.client.post('/api/arms/power',json={'side':'right','enabled':False,'confirmed':True},headers=headers)
            self.assertEqual(response.status_code,409)
            operation.assert_not_called()
    def test_arm_power_status_is_readonly(self):
        with patch('server.hardware_operation',return_value={'components':{}}) as operation:
            self.assertEqual(self.client.get('/api/arms/power').status_code,200)
            operation.assert_called_once_with()

    def test_gripper_power_requires_owner_and_valid_explicit_confirmation(self):
        with patch('server.hardware_operation') as operation:
            self.assertEqual(self.client.post('/api/grippers/power',json={'side':'right','enabled':False,'confirmed':True}).status_code,403)
            headers=self.claim()
            for body in ({'side':'both','enabled':False,'confirmed':True},{'side':'right','enabled':'false','confirmed':True},{'side':'right','enabled':False}):
                self.assertEqual(self.client.post('/api/grippers/power',json=body,headers=headers).status_code,400)
            operation.assert_not_called()
    def test_gripper_power_only_targets_requested_gripper(self):
        headers=self.claim();topics=[]
        self.console.native_feedback=lambda:SimpleNamespace(read=lambda topic,**k:(topics.append(topic) or {'velocities':[0]}))
        for side,enabled in [('left',False),('right',True)]:
            with patch('server.hardware_operation',return_value={'side':side,'enabled':enabled}) as operation:
                result=self.client.post('/api/grippers/power',json={'side':side,'enabled':enabled,'confirmed':True},headers=headers)
                self.assertEqual(result.status_code,200,result.text)
                self.console.job['thread'].join(timeout=2)
                self.assertEqual(self.console.job['state'],'succeeded',self.console.job)
                operation.assert_called_once_with(side,enabled,part='gripper')
        self.assertEqual(topics,['/left_gripper/joint_states','/right_gripper/joint_states'])
    def test_gripper_power_rejects_motion_and_busy_job(self):
        headers=self.claim()
        self.console.native_feedback=lambda:SimpleNamespace(read=lambda *a,**k:{'velocities':[.2]})
        with patch('server.hardware_operation') as operation:
            self.client.post('/api/grippers/power',json={'side':'right','enabled':False,'confirmed':True},headers=headers)
            self.console.job['thread'].join(timeout=2)
            self.assertEqual(self.console.job['state'],'failed')
            self.console.start_job('test',lambda job:job['stop'].wait(2))
            result=self.client.post('/api/grippers/power',json={'side':'right','enabled':False,'confirmed':True},headers=headers)
            self.assertEqual(result.status_code,409)
            operation.assert_not_called()

    def test_arm_enable_cannot_claim_motor_recovered_from_lifecycle_only(self):
        headers=self.claim()
        with patch('server.hardware_operation') as operation:
            result=self.client.post('/api/arms/power',json={'side':'right','enabled':True,'confirmed':True},headers=headers)
            self.assertEqual(result.status_code,400)
            self.assertIn('原厂整机恢复',result.json()['detail'])
            operation.assert_not_called()
    def test_vendor_recovery_requires_explicit_whole_robot_scope(self):
        headers=self.claim()
        with patch('server.motor_recovery') as recover:
            self.assertEqual(self.client.post('/api/motors/recover',json={},headers=headers).status_code,400)
            recover.assert_not_called()
    def test_vendor_recovery_restores_components_then_checks_vendor_state(self):
        headers=self.claim()
        self.console.native_feedback=lambda:SimpleNamespace(read=lambda *a,**k:{'velocities':[0]*6})
        with patch('server.hardware_operation') as operation, patch('server.motor_recovery',side_effect=[{'safety':{'state':7}},{'recovered':True,'safety':{'state':0}}]) as recover:
            result=self.client.post('/api/motors/recover',json={'confirmed_scope':'whole_robot'},headers=headers)
            self.assertEqual(result.status_code,200,result.text)
            self.console.job['thread'].join(timeout=2)
            self.assertEqual(self.console.job['state'],'succeeded',self.console.job)
            self.assertEqual(operation.call_count,2)
            self.assertEqual([c.args for c in operation.call_args_list],[('left',True),('right',True)])
            self.assertTrue(all(not c.kwargs for c in operation.call_args_list))
            self.assertEqual(recover.call_count,2)
            self.assertEqual(recover.call_args.kwargs,{'recover':True,'stop':self.console.job['stop']})
    def test_estopped_vendor_recovery_requires_owner_and_confirmation(self):
        headers=self.claim();self.console.estopped=True
        with patch('server.motor_recovery') as recover:
            self.assertEqual(self.client.post('/api/motors/recover',json={'confirmed_scope':'whole_robot'}).status_code,403)
            self.assertEqual(self.client.post('/api/motors/recover',json={},headers=headers).status_code,400)
            recover.assert_not_called()
        with self.assertRaises(RuntimeError):self.console.require(headers['x-control-token'])
        with self.assertRaises(PermissionError):self.console.start_job('lift',lambda j:None,allow_estop=True)
    def test_estopped_vendor_recovery_only_unlocks_after_working_state(self):
        headers=self.claim();self.console.estopped=True
        self.console.state['readings']['health']={'safety':{'emergency_stop_active':True}}
        self.console.native_feedback=lambda:SimpleNamespace(read=lambda *a,**k:{'velocities':[0]*6})
        with patch('server.hardware_operation'),patch('server.motor_recovery',return_value={'recovered':True,'safety':{'state':0,'error':''}}):
            result=self.client.post('/api/motors/recover',json={'confirmed_scope':'whole_robot'},headers=headers)
            self.assertEqual(result.status_code,200,result.text)
            self.console.job['thread'].join(2)
        self.assertEqual(self.console.job['state'],'succeeded')
        self.assertFalse(self.console.estopped)
    def test_vendor_recovery_failure_or_stop_preserves_lock(self):
        headers=self.claim()
        self.console.native_feedback=lambda:SimpleNamespace(read=lambda *a,**k:{'velocities':[0]*6})
        for outcome in ('not_working','error','stopped'):
            self.console.estopped=True
            def recover(**kw):
                if outcome=='error':raise RuntimeError('reset rejected')
                if outcome=='stopped':self.console.cancel()
                return {'recovered':True,'safety':{'state':7 if outcome=='not_working' else 0}}
            with self.subTest(outcome=outcome),patch('server.hardware_operation'),patch('server.motor_recovery',side_effect=recover):
                result=self.client.post('/api/motors/recover',json={'confirmed_scope':'whole_robot'},headers=headers)
                self.assertEqual(result.status_code,200,result.text)
                self.console.job['thread'].join(2)
                self.assertIn(self.console.job['state'],('failed','cancelled'))
                self.assertTrue(self.console.estopped)
    def test_stop_vendor_recovery_calls_emergency_stop(self):
        self.claim()
        self.console.start_job('motor-recovery',lambda job:job['stop'].wait(2))
        self.console.cancel()
        self.console.job['thread'].join(timeout=2)
        self.assertTrue(any(k=='RobotControl/EmergencyStop' for _,k,_ in self.sdk.calls))

    def test_recovery_is_not_cancelled_by_initial_emergency_but_new_stop_cancels(self):
        self.sdk.emergency=True
        self.claim()
        self.console.state['readings']['health']={'safety':{'emergency_stop_active':True}}
        self.console.start_job('motor-recovery',lambda job:job['stop'].wait(2),allow_estop=True)
        time.sleep(.12)
        self.assertFalse(self.console.job['stop'].is_set())
        self.sdk.emergency=False
        self.console.state['readings']['health']={'safety':{'emergency_stop_active':False}}
        time.sleep(.08)
        self.assertFalse(self.console.job['initial_emergency'])
        self.sdk.emergency=True
        self.console.state['readings']['health']={'safety':{'emergency_stop_active':True}}
        self.assertTrue(self.console.job['stop'].wait(.3))

    def test_recovery_only_session_can_execute_full_recovery_flow(self):
        self.sdk.emergency=True
        headers=self.claim()
        self.console.state['readings']['health']={'safety':{'emergency_stop_active':True}}
        self.console.native_feedback=lambda:SimpleNamespace(read=lambda *a,**kw:{'velocities':[0]*6})
        def recover(**kw):
            if not kw:return {'safety':{'state':0,'error':''}}
            self.assertTrue(kw.get('application'))
            time.sleep(.1)
            self.assertFalse(kw['stop'].is_set())
            self.sdk.emergency=False
            return {'recovered':True,'safety':{'state':0,'error':''}}
        with patch('server.hardware_operation'),patch('server.motor_recovery',side_effect=recover):
            result=self.client.post('/api/motors/recover',json={'confirmed_scope':'whole_robot'},headers=headers)
            self.assertEqual(result.status_code,200,result.text)
            self.console.job['thread'].join(2)
        self.assertEqual(self.console.job['state'],'succeeded',self.console.job)
        self.assertFalse(self.console.estopped)
        self.assertFalse(self.console.recovery_only)
        self.assertEqual(self.console.owner,headers['x-control-token'])
        self.assertTrue(any(key=='System/SetWorkMode' for _,key,_ in self.sdk.calls))
        with patch.object(self.console,'gripper',return_value={'job_id':'gripper-ready'}) as gripper:
            response=self.client.post('/api/gripper',json={'side':'right','target':.1},headers=headers)
            self.assertEqual(response.status_code,200,response.text)
            gripper.assert_called_once()

    def test_recovery_does_not_unlock_when_motion_controller_preparation_fails(self):
        self.sdk.emergency=True
        headers=self.claim()
        self.sdk.emergency=False
        self.console.native_feedback=lambda:SimpleNamespace(read=lambda *a,**kw:{'velocities':[0]*6})
        with patch('server.motor_recovery',return_value={'safety':{'state':0,'error':''}}), \
             patch.object(self.console,'prepare_motion_control',side_effect=RuntimeError('夹爪控制器未激活')):
            response=self.client.post('/api/motors/recover',json={'confirmed_scope':'whole_robot'},headers=headers)
            self.assertEqual(response.status_code,200,response.text)
            self.console.job['thread'].join(2)
        self.assertEqual(self.console.job['state'],'failed')
        self.assertTrue(self.console.recovery_only)
        with patch.object(self.console,'gripper') as gripper:
            response=self.client.post('/api/gripper',json={'side':'right','target':.1},headers=headers)
            self.assertEqual(response.status_code,409,response.text)
            gripper.assert_not_called()

    def test_working_native_state_only_recovers_application_and_confirms_sdk(self):
        self.sdk.emergency=True;headers=self.claim()
        self.console.native_feedback=lambda:SimpleNamespace(read=lambda *a,**kw:{'velocities':[0]*6})
        phases=[]
        def recover(**kw):
            phases.append(kw)
            if kw.get('application'):self.sdk.emergency=False
            return {'recovered':bool(kw),'safety':{'state':0,'error':''}}
        with patch('server.hardware_operation') as hardware,patch('server.motor_recovery',side_effect=recover):
            result=self.client.post('/api/motors/recover',json={'confirmed_scope':'whole_robot'},headers=headers)
            self.console.job['thread'].join(2)
            self.assertEqual(self.console.job['state'],'succeeded',self.console.job)
            hardware.assert_not_called()
        self.assertEqual(len(phases),2)
        self.assertEqual(phases[0],{})
        self.assertTrue(phases[1]['application'])

    def test_joint_speed_accepts_thirty_degrees_and_rejects_above_limit(self):
        headers=self.claim()
        with patch.object(self.console,'start_job',return_value={'job_id':'validation-only'}) as start:
            body={'sides':['left','right'],'targets':[[0,.01,0,0,0,0],[0,.01,0,0,0,0]],'speed':math.radians(30)}
            response=self.client.post('/api/joints',json=body,headers=headers)
            self.assertEqual(response.status_code,200,response.text)
            start.assert_called_once()
            body['speed']=math.radians(30.1)
            self.assertEqual(self.client.post('/api/joints',json=body,headers=headers).status_code,400)
            self.assertEqual(start.call_count,1)

    def test_old_dual_arm_home_request_does_not_start_sdk_motion(self):
        headers = self.claim()
        with patch.object(self.console, 'move_joints') as move:
            response = self.client.post('/api/joints', headers=headers, json={
                'sides': ['left', 'right'], 'targets': [[0]*6, [0]*6], 'speed': math.radians(30),
            })
        self.assertEqual(response.status_code, 409, response.text)
        self.assertIn('刷新网页', response.json()['detail'])
        move.assert_not_called()

    def test_nonfinite_and_overspeed_rejected(self):
        for v in (float('nan'),float('inf'),1):
            with self.assertRaises(ValueError):control.finite(v,-.25,.25)
        self.assertEqual(control.finite(.1,-.25,.25),.1)

if __name__=='__main__':unittest.main()
