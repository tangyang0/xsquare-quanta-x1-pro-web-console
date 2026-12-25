import math
import threading
import time
import unittest
from src.robots.wheeled.control import Console
from src.robots.wheeled.native_feedback import Feedback
from src.robots.wheeled.telemetry import convert


class TelemetryTests(unittest.TestCase):
    def scheduler(self):
        console=Console.__new__(Console)
        console.lock=threading.RLock();console.owner=None;console.job=None
        console._view_until={};console._poll_last={}
        return console

    def test_no_viewer_or_control_means_no_background_reads(self):
        console=self.scheduler()
        self.assertEqual(console._poll_schedule(100),{})
        console._view_until={'arms':99}
        self.assertEqual(console._poll_schedule(100),{})

    def test_overview_only_reads_visible_fields_with_shared_cache(self):
        console=self.scheduler();console._view_until={'overview':110}
        due=console._poll_schedule(100)
        self.assertEqual(set(due),{'health','system','mode','lift'})
        console._poll_last={name:100 for name in due}
        self.assertEqual(console._poll_schedule(100.75),{})
        self.assertEqual(set(console._poll_schedule(101)),{'health','lift'})
        self.assertNotIn('system',console._poll_schedule(104))
        self.assertIn('system',console._poll_schedule(105))

    def test_multiple_pages_share_union_without_duplicate_calls(self):
        console=self.scheduler();console._view_until={'arms':110,'chassis':110}
        due=console._poll_schedule(100)
        self.assertIn('left_pose',due);self.assertIn('odom',due)
        self.assertEqual(len(due),len(set(due)))
        self.assertNotIn('system',due)

    def test_owner_and_running_job_retain_fast_complete_safety_poll(self):
        console=self.scheduler();console.owner='owner'
        due=console._poll_schedule(100);self.assertEqual(len(due),13)
        console._poll_last={name:100 for name in due}
        self.assertEqual(len(console._poll_schedule(100.5)),13)
        console.owner=None;console.job={'state':'running'}
        self.assertEqual(len(console._poll_schedule(100.5)),13)

    def test_head_mapping_uses_names_not_array_order(self):
        self.assertEqual(convert('head',{'name':['head_yaw_joint','head_pitch_joint'],
            'position':[.2,.1]}),{'yaw':.2,'pitch':.1})

    def test_lift_and_gripper_preserve_sdk_units(self):
        self.assertEqual(convert('lift',{'name':['lift_joint'],'position':[.33]}),{'position':.33})
        self.assertEqual(convert('left_grip',{'name':['left_arm_gripper'],'position':[1.2],
            'header':{'frame_id':'gripper'}})['position'],1.2)

    def test_pose_and_odom_preserve_source_header_and_coordinates(self):
        message={'header':{'frame_id':'left_arm_neutral'},'pose':{'position':{'x':.2}}}
        self.assertIs(convert('left_pose',message),message)
        self.assertIs(convert('odom',message),message)

    def test_nonfinite_and_mismatched_joint_feedback_rejected(self):
        for message in ({'name':['lift_joint'],'position':[math.nan]},
                        {'name':['lift_joint'],'position':[]}):
            with self.assertRaises(RuntimeError):convert('lift',message)

    def test_ui_cache_does_not_relax_motion_feedback_freshness(self):
        worker=Feedback.__new__(Feedback);worker.condition=threading.Condition();worker.error=None
        worker.samples={'test':({'stamp':time.time()-.3},time.monotonic()-.3)}
        worker.max_age=.2
        with self.assertRaisesRegex(RuntimeError,'Stale'):worker.read('test')
        worker.max_age=.5
        self.assertIn('stamp',worker.read('test'))


if __name__=='__main__':unittest.main()
