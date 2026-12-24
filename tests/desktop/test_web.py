"""Offline checks; never opens SSH or connects to the SDK."""

import math
import sys
import threading
import unittest
from unittest.mock import patch

from src.robots.desktop import console as web
from src.robots.desktop.bridge import plan_for, run_action, sequence

Q = [0.0, 0.02, -0.02, 0.0, 0.0, 0.0] * 2


class Desktop(unittest.TestCase):
    def setUp(self):
        web.cfg.setdefault("device_sn", "offline")
        web.cfg.setdefault("desktop_workcell", True)
        web.release()
        web.active = None
        web.latest.clear()
        for i in range(3):
            web.latest[i] = (web.clock(), b"frame")
        web.latest[3] = (web.clock(), Q + [0.0, 0.0])
        web.latest["status"] = (
            web.clock(),
            dict(
                mode="idle",
                arms=["idle"] * 2,
                enabled=True,
                busy=False,
                estop=False,
                faults=[],
            ),
        )

    def test_closed_encoder_sample(self):
        from src.robots.desktop.robot_sdk.model_service import closed_sample

        ref = -0.005
        self.assertTrue(closed_sample(ref, ref + 0.00038147, ref))
        self.assertFalse(closed_sample(ref, ref, None))
        self.assertFalse(closed_sample(ref, 0.03, ref))
        self.assertFalse(closed_sample(ref - 0.0007, ref, ref))
        self.assertFalse(closed_sample(-0.1, -0.1, -0.1))

    def test_obstacle_configuration(self):
        from src.robots.desktop.robot_sdk.model_service import box_array

        self.assertEqual(box_array({}).shape, (0, 2, 3))
        self.assertEqual(box_array({"test": [[0, 0, 0], [1, 1, 1]]}).shape, (1, 2, 3))
        for bad in (None, [], {"bad": [[0, 0, 0], [1, 0, 1]]}, {"bad": [1, 2]}):
            with self.assertRaises(ValueError):
                box_array(bad)

    def test_recover_rpc(self):
        web.latest["status"] = (
            web.clock(),
            {
                "mode": "idle",
                "arms": ["idle", "idle"],
                "enabled": True,
                "busy": False,
                "estop": True,
                "faults": [],
            },
        )
        with patch("src.robots.desktop.console.subprocess.run") as call:
            web.dispatch({"op": "recover"}, None)
            call.assert_called_once_with(
                web.command("recover"), check=True, timeout=10, capture_output=True
            )

    def test_robot_local(self):
        for mode in ("status", "standby", "video", "estop"):
            cmd = web.command(mode)
            self.assertEqual(cmd[0], sys.executable)
            self.assertEqual(cmd[4], mode)
            self.assertNotIn("ssh", cmd)

    def test_lan(self):
        from src.api.desktop import on_lan
        import ipaddress

        iface = ipaddress.ip_interface("192.168.1.22/24")
        self.assertTrue(on_lan(iface, "192.168.1.21"))
        self.assertFalse(on_lan(iface, "192.168.2.21"))

    def test_lease(self):
        token = web.dispatch(dict(op="claim"), None)["token"]
        for op in ("claim", "ping", "move", "release"):
            with self.assertRaises(ValueError):
                web.dispatch(dict(op=op), "wrong")
        web.dispatch(dict(op="ping"), token)
        web.until = 0
        with self.assertRaises(ValueError):
            web.dispatch(dict(op="move"), token)

    def test_reason(self):
        web.dispatch(dict(op="claim"), None)
        self.assertIsNone(web.disconnect_reason())
        web.latest.pop(2)
        self.assertEqual(web.disconnect_reason(), "右腕相机反馈超时")
        web.until = 0
        self.assertEqual(web.disconnect_reason(), "网页心跳超时")

    def test_stop(self):
        web.active = threading.Event()
        web.dispatch(dict(op="stop"), None)
        self.assertTrue(web.active.is_set())

    def test_stale(self):
        web.latest[3] = (web.clock() - 4, Q)
        with self.assertRaises(ValueError):
            web.dispatch(dict(op="claim"), None)

    def test_estop_lock(self):
        web.latest["status"][1]["estop"] = True
        with self.assertRaises(ValueError):
            web.dispatch(dict(op="claim"), None)

    def test_steps(self):
        for side in ("left", "right"):
            for j in range(1, 7):
                plan = plan_for(
                    web.cfg, Q, dict(kind="step", side=side, joint=j, value=0.1)
                )
                changed = plan["parts"][0][1][0][1]
                self.assertEqual(
                    [k + 1 for k, v in enumerate(changed) if v != Q[k]], [j]
                )

    def test_sequence(self):
        plan = plan_for(web.cfg, Q, dict(kind="zero", side="both"))
        self.assertEqual(
            [x["side"] for x in sequence(dict(kind="zero", side="both"))], ["both"]
        )
        self.assertEqual(plan["name"], "official_mode9_home")
        self.assertEqual(plan["parts"], [["mode9_home", 0]])
        with self.assertRaises(ValueError):
            sequence(dict(kind="zero", side="left"))
        for value in (-1, 1.01, True):
            with self.assertRaises(ValueError):
                plan_for(web.cfg, Q, dict(kind="opening", side="left", value=value))
        for i in range(1, 7):
            p = plan_for(web.cfg, Q, dict(kind="angle", side="right", joint=i, value=0))
            self.assertEqual(p["parts"][0][1][0][1][i - 1], 0)

    def test_zero(self):
        plan = plan_for(web.cfg, Q, dict(kind="zero", side="both"))
        self.assertEqual(plan["arm"], 1)
        self.assertEqual(plan["parts"], [["mode9_home", 0]])

    def test_diagnosis(self):
        import json

        r = dict(
            arms={"left": [Q, -0.00134], "right": [Q, -0.01]},
            limits={k + "_arm_gripper": [0, 1.526] for k in ("left", "right")},
            components={"left_gripper": "error", "right_gripper": "error"},
            motors={"left_gripper": [0, [0]], "right_gripper": [1, [8]]},
            units={"left_gripper": [2, 0], "right_gripper": [2, 1]},
            frames={"front": 1234},
            controllers={},
            version="sample",
            service=False,
        )
        with (
            patch(
                "src.robots.desktop.console.subprocess.check_output",
                return_value=json.dumps(r),
            ),
            patch(
                "src.robots.desktop.console.blockers",
                return_value=["problem", "当前姿态未通过运动检查，请核对"],
            ),
            patch(
                "src.robots.desktop.console.notices",
                return_value=["notice", "left_gripper SDK 组件状态 error"],
            ),
        ):
            result = web.dispatch({"op": "check"}, None)
        self.assertEqual(result["issues"], ["problem"])
        self.assertEqual(result["ignored"], ["left_gripper"])
        self.assertEqual(
            result["notices"], ["notice", "right_gripper 开度反馈异常，请检查传感器"]
        )
        self.assertIs(result["service"], False)
        self.assertEqual(result["frames"], ["front"])
        self.assertIsNone(web.lease)

    def test_measured(self):
        job = dict(kind="angle", side="left", joint=4, value=0, start=Q)
        self.assertEqual(web.measured_result(job, Q)[0], "success")
        drift = Q.copy()
        drift[3] = math.radians(1.6)
        self.assertEqual(web.measured_result(job, drift)[0], "unknown")
        self.assertEqual(web.measured_result(job, None)[0], "unknown")

    def test_joint_tolerances(self):
        for offset, side in [(0, "left"), (6, "right")]:
            for j in range(1, 7):
                job = dict(kind="angle", side=side, joint=j, value=10, start=[0.0] * 12)
                q = job["start"].copy()
                for error in (0.19, 0.21, 1.49, 1.5, 1.51):
                    q[offset + j - 1] = math.radians(10 - error)
                    expected = (
                        "success" if error <= (1.5 if j >= 4 else 0.2) else "unknown"
                    )
                    self.assertEqual(web.measured_result(job, q)[0], expected)
                job.update(kind="step", value=0.5)
                self.assertEqual(web.measured_result(job, job["start"])[0], "unknown")

    def test_estop_rpc_mock(self):
        with patch("src.robots.desktop.console.subprocess.run") as call:
            web.dispatch(dict(op="estop"), None)
            self.assertEqual(call.call_args.args[0], web.command("estop"))
            self.assertTrue(call.call_args.kwargs["check"])

    def test_standby_idle(self):
        from unittest.mock import Mock

        dummy = Mock()
        dummy.poll.return_value = None
        with (
            patch("src.robots.desktop.console.launch", return_value=dummy),
            patch(
                "src.robots.desktop.console.select.select", return_value=([], [], [])
            ),
            patch("src.robots.desktop.console.threading.Thread"),
        ):
            web.dispatch(dict(op="claim"), None)
            web.manage_standby()
            dummy.stdin.write.assert_not_called()
            with self.assertRaises(ValueError):
                web.dispatch(dict(op="move"), web.lease)
            dummy.stdout.readline.side_effect = [b"PRIMED\n", b"ACQUIRED\n"]
            with patch(
                "src.robots.desktop.console.select.select",
                return_value=([dummy.stdout], [], []),
            ):
                web.manage_standby()
                dummy.stdin.write.assert_called_once_with(b'{"op":"claim"}\n')
                self.assertFalse(web.retained)
                web.manage_standby()
                self.assertTrue(web.retained)
            web.last_prep = web.clock() - 26
            web.manage_standby()
            self.assertTrue(web.retained)
            self.assertIsNotNone(web.lease)
            web.release()

    def test_home_keeps_controller_for_next_command(self):
        from unittest.mock import Mock

        token = web.dispatch({"op": "claim"}, None)["token"]
        proc = Mock()
        proc.poll.return_value = None
        proc.stdout.readline.return_value = b"WEB_ACTION_COMPLETE\n"
        web.warm = proc
        web.primed = web.retained = True
        web.latest["status"][1]["mode"] = "sdk"
        with (
            patch.object(web.select, "select", return_value=([proc.stdout], [], [])),
            patch.object(web.subprocess, "run", side_effect=AssertionError),
            patch.object(web.threading, "Thread"),
        ):
            try:
                for job in (dict(kind="zero", side="both"),
                            dict(kind="angle", side="right", joint=1, value=0.0)):
                    web.latest[3] = (web.clock() + 0.5, Q + [0., 0.])
                    result = web.dispatch(dict(op="move", job=job), token)
                    self.assertEqual(result["status"], "success")
                    self.assertIs(web.warm, proc)
                    self.assertTrue(web.retained)
                    web.dispatch(dict(op="ping"), token)
            finally:
                web.release()

    def test_result(self):
        for rc, out, stop, want in [
            (0, "WEB_ACTION_COMPLETE", False, "success"),
            (0, "", False, "unknown"),
            (1, "refused", False, "failed"),
            (255, "lost", False, "unknown"),
            (1, "stop", True, "unknown"),
        ]:
            self.assertEqual(web.outcome(rc, out, stop)[0], want)

    def test_limits(self):
        for job in [
            dict(kind="step", side="left", joint=1, value=2),
            dict(kind="home", side="left"),
            dict(kind="grip", side="right", value=0.32),
            dict(kind="full-open", side="left"),
            dict(kind="full-open", side="right"),
            dict(kind="first-lift", side="right"),
            dict(kind="step", side="right", joint=2, value=-1),
        ]:
            with self.assertRaises(ValueError):
                plan_for(web.cfg, [0.0] * 12, job)

    def test_grip(self):
        for side in ("left", "right"):
            for value in (0, 0.1, 0.5, 1):
                self.assertEqual(
                    plan_for(web.cfg, Q, dict(kind="opening", side=side, value=value))[
                        "parts"
                    ],
                    [["set_gripper", value * 1.526]],
                )

    def test_mock_session(self):
        # Substitute an isolated dummy process for the robot server, no live code.
        script = """import json,sys
def ready(): print('1 ready',json.dumps([0.,.02,-.02,0.,0.,0.]*2),'a'*24,flush=True)
ready()
p=json.loads(input())
assert p['token']=='a'*24 and p['arm']==1 and p['parts']==[['set_gripper',0.763]]
print('2 end desktop_opening',flush=True)
ready()
assert input()=='exit'
"""
        self.simulate(script, dict(kind="opening", side="right", value=0.5, start=Q))

    def test_mode9_session_plan(self):
        script = """import json
q=[0.,.02,-.02,0.,0.,0.]*2
print('1 ready',json.dumps(q),'a'*24,flush=True)
p=json.loads(input())
assert p['token']=='a'*24 and p['arm']==1 and p['parts']==[['mode9_home',0]]
print('2 end official_mode9_home',flush=True)
print('1 ready',json.dumps([0.]*12),'b'*24,flush=True)
assert input()=='exit'
"""
        self.simulate(script, dict(kind="zero", side="both", start=Q))

    def simulate(self, script, job):
        orig = web.subprocess.Popen

        def fake(cmd, **kw):
            return orig([sys.executable, "-c", script], **kw)

        with (
            patch("src.robots.desktop.bridge.subprocess.Popen", side_effect=fake),
            patch(
                "src.robots.desktop.bridge.select.select",
                wraps=__import__("select").select,
            ) as poll,
        ):

            def just_pipe(read, write, err, timeout):
                return poll._mock_wraps(read[1:], write, err, timeout)

            poll.side_effect = just_pipe
            run_action(web.cfg, job)


if __name__ == "__main__":
    unittest.main()
