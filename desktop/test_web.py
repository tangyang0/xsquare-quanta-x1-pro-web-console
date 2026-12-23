"""Offline checks; never opens SSH or connects to the SDK."""

import os
import sys
import threading
import unittest
from pathlib import Path
from unittest.mock import patch

os.environ.setdefault(
    "QUANTA_CONTROL", str(Path(__file__).resolve().parents[2] / "quanta-codex-control")
)
import web
from bridge import plan_for, run_action

Q = [0.0, 0.02, -0.02, 0.0, 0.0, 0.0] * 2


class Desktop(unittest.TestCase):
    def setUp(self):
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

    def test_lease(self):
        token = web.dispatch(dict(op="claim"), None)["token"]
        for op in ("claim", "ping", "move", "release"):
            with self.assertRaises(ValueError):
                web.dispatch(dict(op=op), "wrong")
        web.dispatch(dict(op="ping"), token)
        web.until = 0
        with self.assertRaises(ValueError):
            web.dispatch(dict(op="move"), token)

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

    def test_zero(self):
        from planning import path
        import numpy as np

        for idx, side in enumerate(("left", "right")):
            plan = plan_for(web.cfg, Q, dict(kind="zero", side=side))
            self.assertEqual(plan["arm"], idx)
            self.assertEqual(plan["parts"], [["joint_zero", [[0.005, [0.0] * 6]]]])
            curve = path(
                np.array(Q[6 * idx : 6 * idx + 6]),
                plan["parts"][0][1],
                web.cfg["arms"][side],
                web.cfg["motion"],
            )
            np.testing.assert_allclose(curve[-1], 0, atol=1e-6)

    def test_diagnosis(self):
        import json

        r = dict(
            arms={"left": [Q, 0], "right": [Q, 0]},
            frames={"front": 1234},
            controllers={},
            version="sample",
            service=False,
        )
        with (
            patch("web.subprocess.check_output", return_value=json.dumps(r)),
            patch("web.blockers", return_value=["problem"]),
            patch("web.notices", return_value=["notice"]),
        ):
            result = web.dispatch({"op": "check"}, None)
        self.assertEqual(result["issues"], ["problem"])
        self.assertEqual(result["notices"], ["notice"])
        self.assertEqual(result["frames"], ["front"])
        self.assertIsNone(web.lease)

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
            for value in (0, 0.08, 0.31):
                self.assertEqual(
                    plan_for(web.cfg, Q, dict(kind="grip", side=side, value=value))[
                        "parts"
                    ],
                    [["set_gripper", value]],
                )

    def test_mock_session(self):
        # Substitute an isolated dummy process for the robot server, no live code.
        script = """import json,sys
def ready(): print('1 ready',json.dumps([0.,.02,-.02,0.,0.,0.]*2),'a'*24,flush=True)
ready()
p=json.loads(input())
assert p['token']=='a'*24 and p['arm']==1 and p['parts']==[['set_gripper',0.08]]
print('2 end grip',flush=True)
ready()
assert input()=='exit'
"""
        orig = web.subprocess.Popen

        def fake(cmd, **kw):
            return orig([sys.executable, "-c", script], **kw)

        with (
            patch("bridge.subprocess.Popen", side_effect=fake),
            patch("bridge.select.select", wraps=__import__("select").select) as poll,
        ):

            def just_pipe(read, write, err, timeout):
                return poll._mock_wraps(read[1:], write, err, timeout)

            poll.side_effect = just_pipe
            run_action(web.cfg, dict(kind="grip", side="right", value=0.08, start=Q))


if __name__ == "__main__":
    unittest.main()
