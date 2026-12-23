import subprocess
import sys
import unittest
from unittest.mock import patch
import numpy as np
from src.robots.wheeled import scene_client
from src.robots.wheeled.pose_path import validate_scene

SPAWN = subprocess.Popen
SCRIPT = """
import json,sys,time
for line in sys.stdin:
    d=json.loads(line)
    kind=d['kind']
    if kind=='exit':break
    if kind=='stall':time.sleep(3)
    print(json.dumps({'tag':'old' if kind=='stale' else d['tag'],'checked':len(d.get('samples',[]))}),flush=True)
"""


class Checks(unittest.TestCase):
    def setUp(self):
        def fake(cmd,**kwargs):
            return SPAWN([sys.executable,'-u','-c',SCRIPT],**kwargs)
        stub=patch('src.robots.wheeled.scene_client.subprocess.Popen',side_effect=fake)
        self.launch=stub.start()
        self.addCleanup(stub.stop)
        self.addCleanup(scene_client._close)

    def test_reuse_and_large_packet(self):
        for count in [81,1500]:
            validate_scene([],np.zeros((count,6)),np.zeros(6))
        self.assertEqual(self.launch.call_count,1)

    def test_bad_responses_fail_closed_then_reconnect(self):
        for case in ['stale','exit','stall']:
            with self.assertRaises(RuntimeError):
                scene_client.query(dict(kind=case),timeout=.3)
            self.assertIsNone(scene_client._worker)
        validate_scene([],np.zeros((81,6)),np.zeros(6))

    def test_partial_check_fails(self):
        with patch('src.robots.wheeled.scene_client.query',return_value={'checked':80}),self.assertRaises(RuntimeError):
            validate_scene([],np.zeros((81,6)),np.zeros(6))
