import subprocess
import sys
import threading
import unittest
from unittest.mock import patch
from src.robots.wheeled import lift_trajectory as bridge


class LiftBridgeTests(unittest.TestCase):
    def run_child(self, source, stop=None, update=None):
        original = subprocess.Popen
        def start(args, **kw):
            self.assertEqual(args[:4], ['docker', 'exec', '-i', 'ex001-sdk_server-1'])
            return original([sys.executable, '-u', '-c', source], **kw)
        with patch.object(bridge.subprocess, 'Popen', side_effect=start):
            return bridge.run_lift_trajectory(.3, .1, stop or threading.Event(), update or (lambda row: None))

    def test_progress_and_success_from_child(self):
        updates=[]
        result=self.run_child('print(\'{"event":"progress","actual":0.4}\');print(\'{"event":"finished","actual":0.3}\')',update=updates.append)
        self.assertEqual(updates,[{'actual':.4}]);self.assertEqual(result['actual'],.3)

    def test_completed_child_waiting_for_stdin_is_released(self):
        source='import sys;print(\'{"event":"finished","actual":0.3}\',flush=True);sys.stdin.buffer.read(1)'
        self.assertEqual(self.run_child(source)['actual'],.3)

    def test_confirmed_completion_with_slow_cleanup_is_not_uncertain_motion(self):
        source='import time;print(\'{"event":"finished","actual":0.3}\',flush=True);time.sleep(30)'
        self.assertEqual(self.run_child(source)['actual'],.3)

    def test_stop_reaches_child_stdin_and_waits_for_confirmation(self):
        stop=threading.Event()
        source='import sys;print(\'{"event":"progress","actual":0.4}\',flush=True);sys.stdin.buffer.read(1);print(\'{"event":"finished","cancelled":true}\')'
        result=self.run_child(source,stop,lambda row:stop.set())
        self.assertTrue(result['cancelled'])

    def test_unexpected_child_exit_is_uncertain(self):
        with self.assertRaises(bridge.LiftTrajectoryError) as error:
            self.run_child('raise SystemExit(1)')
        self.assertTrue(error.exception.uncertain_motion)

    def test_reported_preflight_error_does_not_claim_motion_started(self):
        with self.assertRaises(bridge.LiftTrajectoryError) as error:
            self.run_child('print(\'{"error":"unavailable","uncertain_motion":false}\');raise SystemExit(1)')
        self.assertFalse(error.exception.uncertain_motion)

    def test_already_cancelled_job_never_spawns(self):
        stop=threading.Event();stop.set()
        with patch.object(bridge.subprocess,'Popen') as start:
            self.assertTrue(bridge.run_lift_trajectory(.3,.1,stop,lambda row:None)['cancelled'])
        start.assert_not_called()
