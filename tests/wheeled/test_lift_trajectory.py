"""Exercise the native helper without sending anything to the real robot."""
import contextlib
import io
import json
import math
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch
from src.robots.wheeled import ros_lift_trajectory as helper


class Message:
    def __init__(self, **kw):
        self.__dict__.update(kw)


class Goal:
    def __init__(self):
        self.trajectory = NS(joint_names=[], header=NS(stamp=None), points=[])


class Request(Message):
    STRICT = 2


class Future:
    def __init__(self, value): self.value = value
    def done(self): return True
    def exception(self): return None
    def result(self): return self.value


class NativeLiftTests(unittest.TestCase):
    def run_helper(self, inspect=False, fault=None):
        sim = NS(now=1000., receive=None, goal=None, sent=[], switched=[], cancelled=False,
                 watch=None, callbacks=[], active={'lift_absolute_movej_controller':'active',
                    'lift_joint_trajectory_controller':'inactive','left_arm_joint_controller':'active'})
        def goal_time():
            stamp=sim.goal.trajectory.header.stamp
            return stamp.sec+stamp.nanosec/1e9
        def finished():
            if not sim.goal:return False
            t=sim.goal.trajectory.points[-1].time_from_start
            return sim.cancelled or sim.now >= goal_time()+t.sec+t.nanosec/1e9
        result=NS(done=finished,exception=lambda:None,
                  result=lambda:NS(status=5 if sim.cancelled else 4,
                                   result=NS(error_code=0,error_string='')))
        def cancel():
            sim.cancelled=fault!='cancel_failed'
            return Future(NS(goals_canceling=[1] if sim.cancelled else []))
        handle=NS(accepted=fault!='rejected',get_result_async=lambda:result,cancel_goal_async=cancel)
        def send(goal):
            sim.sent.append(goal);sim.goal=goal
            return Future(handle)
        class Thread:
            def __init__(self,target,**kw):self.target=target
            def start(self):sim.watch=self.target
        def spin(node,timeout_sec):
            sim.now += .025
            q=.5
            if sim.goal:
                t=sim.goal.trajectory.points[-1].time_from_start
                points=[(p.time_from_start.sec+p.time_from_start.nanosec/1e9,p.positions[0],p.velocities[0],p.accelerations[0]) for p in sim.goal.trajectory.points]
                q=helper.reference(points,sim.now-goal_time())
                if fault in ('tracking','cancel_failed'):q+=.05
                if fault=='cancel' and sim.watch:
                    callback=sim.watch;sim.watch=None;callback()
            if sim.receive:
                stamp=sim.now-(1 if fault=='stale' and sim.goal else 0)
                sim.receive(NS(name=['lift_joint'],position=[q],velocity=[.02 if fault=='moving' else 0.],
                    header=NS(stamp=NS(sec=int(stamp),nanosec=round((stamp%1)*1e9)))))
        def create_client(kind,name):
            def call(request):
                sim.callbacks.append(name)
                if name.endswith('/get_parameters'):
                    return Future(NS(values=[NS(string_value='linear' if fault=='interpolation' else 'splines'),
                        NS(string_array_value=['lift_joint']),NS(string_array_value=['position']),
                        NS(string_array_value=['lift_joint' if fault=='safety_prefix' else 'safety_controller/lift_joint'])]))
                if name.endswith('/list_controllers'):
                    return Future(NS(controller=[NS(name=n,state=s) for n,s in sim.active.items()]))
                sim.switched.append(request)
                if fault!='switch_failed':
                    sim.active['lift_absolute_movej_controller']='inactive'
                    sim.active['lift_joint_trajectory_controller']='active'
                    if fault=='other_controller':sim.active['left_arm_joint_controller']='inactive'
                return Future(NS(ok=fault!='switch_failed'))
            return NS(wait_for_service=lambda **kw:True,call_async=call)
        node=NS(create_client=create_client,destroy_client=lambda c:None,
            create_subscription=lambda cls,topic,cb,qos:setattr(sim,'receive',cb),
            get_clock=lambda:NS(now=lambda:NS(nanoseconds=round(sim.now*1e9))),destroy_node=lambda:None)
        ros=NS(init=lambda:None,shutdown=lambda:None,create_node=lambda name:node,spin_once=spin)
        action=NS(wait_for_server=lambda **kw:True,send_goal_async=send,destroy=lambda:None)
        service=NS(Request=Request)
        modules={'rclpy':ros,'rclpy.action':NS(ActionClient=lambda *a:action),
            'rclpy.qos':NS(qos_profile_sensor_data=None),
            'builtin_interfaces.msg':NS(Duration=Message,Time=Message),
            'sensor_msgs.msg':NS(JointState=Message),'trajectory_msgs.msg':NS(JointTrajectoryPoint=Message),
            'control_msgs.action':NS(FollowJointTrajectory=NS(Goal=Goal)),
            'control_msgs.msg':NS(JointTolerance=Message),
            'controller_manager_msgs.srv':NS(ListControllers=service,SwitchController=service),
            'rcl_interfaces.srv':NS(GetParameters=service)}
        output=io.StringIO()
        with patch.dict(sys.modules,modules),patch.object(sys,'argv',['helper',*(['--inspect'] if inspect else ['.3','.1'])]), \
             patch.object(sys,'stdin',NS(fileno=lambda:0)),patch.object(helper.os,'read',lambda fd,n:b''), \
             patch.object(helper.threading,'Thread',Thread),patch.object(helper.time,'monotonic',lambda:sim.now), \
             contextlib.redirect_stdout(output):
            code=helper.main()
        return sim,code,[json.loads(s) for s in output.getvalue().splitlines()]

    def test_inspection_is_read_only(self):
        sim,code,rows=self.run_helper(inspect=True)
        self.assertEqual(code,0);self.assertTrue(rows[-1]['readonly'])
        self.assertEqual(sim.sent,[]);self.assertEqual(sim.switched,[])

    def test_single_goal_rest_endpoints_and_lift_only_switch(self):
        sim,code,rows=self.run_helper()
        self.assertEqual(code,0,rows[-1]);self.assertEqual(len(sim.sent),1)
        request=sim.switched[0]
        self.assertEqual(request.activate_controllers,['lift_joint_trajectory_controller'])
        self.assertEqual(request.deactivate_controllers,['lift_absolute_movej_controller'])
        self.assertEqual(request.strictness,2)
        points=sim.sent[0].trajectory.points
        self.assertEqual([points[0].positions,points[-1].positions],[[.5],[.3]])
        self.assertTrue(all(p.velocities==[0.] and p.accelerations==[0.] for p in (points[0],points[-1])))
        self.assertEqual(rows[-1]['progress'],1.)
        self.assertAlmostEqual(rows[-1]['actual'],.3)

    def test_rejects_bad_setup_without_sending_goal(self):
        for fault in ('interpolation','safety_prefix','moving','switch_failed','other_controller'):
            with self.subTest(fault=fault):
                sim,code,rows=self.run_helper(fault=fault)
                self.assertEqual(code,1);self.assertEqual(sim.sent,[])
                self.assertFalse(rows[-1]['uncertain_motion'])

    def test_rejected_goal_is_failure(self):
        sim,code,rows=self.run_helper(fault='rejected')
        self.assertEqual(code,1);self.assertIn('拒绝',rows[-1]['error'])
        self.assertFalse(rows[-1]['uncertain_motion'])

    def test_stale_feedback_and_tracking_error_cancel_goal(self):
        for fault in ('stale','tracking'):
            with self.subTest(fault=fault):
                sim,code,rows=self.run_helper(fault=fault)
                self.assertEqual(code,1);self.assertTrue(sim.cancelled)
                self.assertFalse(rows[-1]['uncertain_motion'])

    def test_parent_cancel_is_acknowledged(self):
        sim,code,rows=self.run_helper(fault='cancel')
        self.assertEqual(code,0);self.assertTrue(sim.cancelled)
        self.assertTrue(rows[-1]['cancelled'])

    def test_cancel_failure_marks_motion_uncertain(self):
        sim,code,rows=self.run_helper(fault='cancel_failed')
        self.assertEqual(code,1);self.assertTrue(rows[-1]['uncertain_motion'])

    def test_s_curve_velocity_acceleration_jerk_and_no_overshoot(self):
        for target in (.100001,.15,.78,0.):
            for speed in (.002,.015,.1):
                points=helper.plan_trajectory(.1,target,speed)
                for first,last in zip(points,points[1:]):
                    t,q,v,a=first;dt=last[0]-t
                    jerk=(last[3]-a)/dt
                    self.assertLessEqual(abs(jerk),1.+1e-10)
                    for i in range(101):
                        u=i*dt/100
                        self.assertLessEqual(abs(v+a*u+jerk*u*u/2),speed+1e-10)
                        self.assertLessEqual(abs(a+jerk*u),.5+1e-10)
                    self.assertAlmostEqual(q+v*dt+a*dt*dt/2+jerk*dt**3/6,last[1])
                samples=[helper.reference(points,i*points[-1][0]/100) for i in range(101)]
                self.assertAlmostEqual(samples[0],.1);self.assertAlmostEqual(samples[-1],target)
                self.assertTrue(all(min(.1,target)-1e-10<=q<=max(.1,target)+1e-10 for q in samples))
                self.assertTrue(all((b-a)*(target-.1)>=-1e-12 for a,b in zip(samples,samples[1:])))

    def test_long_move_has_requested_cruise_speed(self):
        points=helper.plan_trajectory(0.,.78,.1)
        self.assertTrue(any(abs(v-.1)<1e-10 and abs(a)<1e-10 for t,q,v,a in points[1:-1]))
        self.assertLess(points[-1][0],9.1)
