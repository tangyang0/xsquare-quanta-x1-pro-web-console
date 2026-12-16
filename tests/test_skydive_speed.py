import math
import threading
import time
import unittest
from unittest.mock import Mock
import numpy as np
from starlette.requests import Request
from control import Console, joint_fraction, joint_timing
from server import skydive_profile


class SpeedTests(unittest.TestCase):
    def test_profile_only_from_local_skydive(self):
        def profile(port, host, body):
            return skydive_profile(Request(dict(type='http', scheme='http', path='/api/joints',
                headers=[(b'host', f'robot:{port}'.encode())], client=(host, 1234))), body)
        self.assertEqual(profile(8088, '127.0.0.1', {}), {})
        self.assertEqual(profile(8089, '127.0.0.1', {'profile':'skydive'}), {'skydive':True})
        for port,host in [(8088,'127.0.0.1'),(8089,'192.168.0.1')]:
            with self.assertRaises(PermissionError):
                profile(port,host,{'profile':'skydive'})

    def test_joint_plan(self):
        for length in [0, .005, .3, 1.7, 3.]:
            total,ramp=joint_timing(length,1.12)
            t=np.linspace(0,total,2001)
            q=np.array([length*joint_fraction(x,total,ramp) for x in t])
            self.assertAlmostEqual(q[-1],length)
            self.assertLessEqual(np.max(np.abs(np.diff(q)))/t[1],1.120001)
            self.assertLessEqual(np.max(np.abs(np.diff(q,2)))/t[1]**2,3.910001)

    def test_grip_demo(self):
        c=Mock()
        c.hardware={'arms':{'left':{'gripper_closed_rad':0.,'gripper_open_rad':1.526}}}
        samples=[]
        def send(key,data=None,*args):
            if key.endswith('/GetPosition'):
                return {'position':.005}
            samples.append(data['position'])
        c.rpc.side_effect=send
        c.start_job.side_effect=lambda name,work: work({'stop':threading.Event()})
        start=time.monotonic()
        Console.gripper(c,'left',.28,1.526*.4505,skydive=True)
        self.assertGreaterEqual(time.monotonic()-start,.5)
        self.assertGreater(len(samples),40)
        self.assertAlmostEqual(samples[-1],.28)
        self.assertTrue(np.all(np.diff(samples)>=0))
        with self.assertRaises(ValueError):
            Console.gripper(c,'left',.28,1.526*.4505)

    def test_speed_caps(self):
        c=Mock()
        c.hardware={'arms':{'left':{'lower':[-2]*6,'upper':[2]*6}}}
        c.current_pose.return_value={'position':dict(x=0,y=0,z=0),'orientation':dict(w=1)}
        Console.move_pose(c,'left',[0]*3,[0]*3,.30,1,skydive=True)
        Console.move_joints(c,['left'],[[0]*6],math.radians(64.17),skydive=True)
        for sky,linear,angular in [(False,.30,1),(True,.31,1),(True,.3,1.01)]:
            with self.assertRaises(ValueError):
                Console.move_pose(c,'left',[0]*3,[0]*3,linear,angular,skydive=sky)
        with self.assertRaises(ValueError):
            Console.move_joints(c,['left'],[[0]*6],1.13,skydive=True)
