"""Offline TCP jogging through the desktop motion planner."""

import unittest
from unittest.mock import patch

import numpy as np

from src.robots.desktop import console
from src.robots.desktop.bridge import plan_for
from src.robots.desktop.kinematics import TCP_AXES, tcp_change, tcp_delta
from src.robots.desktop.planning import path


class DesktopTCP(unittest.TestCase):
    def setUp(self):
        self.q = [0.3, 1.2, -1.6, 0.4, -0.8, -0.14]
        self.arms = {
            side: dict(
                console.cfg["arms"][side],
                base_xyz=[0, y, 0.1455],
                base_rpy=[0, 0, 0.12],
                tool_xyz=[0.21408, 0, -0.00593],
            )
            for side, y in (("left", 0.29), ("right", -0.29))
        }
        self.cfg = dict(console.cfg, arms=self.arms)

    def test_full_jog_matrix(self):
        for i, (side, arm) in enumerate(self.arms.items()):
            for axis in TCP_AXES:
                for step in (
                    (0.1, 1, 2, 3.25, 5) if len(axis) == 1 else (0.1, 0.5, 0.75, 1, 2)
                ):
                    for value in (-step, step):
                        with self.subTest(side=side, axis=axis, value=value):
                            start = [0.0] * 12
                            sl = slice(6 * i, 6 * i + 6)
                            start[sl] = self.q
                            job = dict(
                                kind="tcp",
                                side=side,
                                axis=axis,
                                value=value,
                                start=start,
                            )
                            plan = plan_for(self.cfg, start, job)
                            self.assertEqual(plan["arm"], i)
                            curve = path(
                                np.array(self.q),
                                plan["parts"][0][1],
                                arm,
                                self.cfg["motion"],
                            )
                            target = tcp_delta(axis, value)
                            actual = tcp_change(self.q, curve[-1], arm)
                            np.testing.assert_allclose(actual, target, atol=2e-5)
                            end = start.copy()
                            end[sl] = curve[-1]
                            with patch.object(console, "cfg", self.cfg):
                                self.assertEqual(
                                    console.measured_result(job, end)[0], "success"
                                )
                                self.assertEqual(
                                    console.measured_result(job, start)[0], "unknown"
                                )

    def test_custom_longer_steps(self):
        for axis, value in (("Z", 20.5), ("RX", -10)):
            plan = plan_for(
                self.cfg,
                self.q * 2,
                dict(kind="tcp", side="left", axis=axis, value=value),
            )
            end = plan["parts"][0][1][-1][1]
            np.testing.assert_allclose(
                tcp_change(self.q, end, self.arms["left"]),
                tcp_delta(axis, value),
                atol=2e-5,
            )

    def test_large_joint_excursion_rejected(self):
        q = [0.3, 1.6, -2.1, 1.2, -0.46, -0.14]
        with self.assertRaisesRegex(ValueError, "过大关节变化"):
            plan_for(self.cfg, q * 2, dict(kind="tcp", side="left", axis="RY", value=2))

    def test_invalid_and_unreachable(self):
        for axis, value in (
            ("X", True),
            ("X", 0),
            ("RX", -0.09),
            ("Z", 1e100),
            ("RY", float("inf")),
            ("bad", 1),
            ("Y", float("nan")),
        ):
            with self.assertRaises(ValueError):
                plan_for(
                    self.cfg,
                    self.q * 2,
                    dict(kind="tcp", side="left", axis=axis, value=value),
                )
        with self.assertRaises(ValueError):
            plan_for(
                self.cfg, [0.0] * 12, dict(kind="tcp", side="left", axis="X", value=-5)
            )
