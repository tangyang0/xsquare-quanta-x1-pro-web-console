"""Desktop plan encoding and single gripper commands."""

import json, re
from src.robots.desktop.planning import validate, vector


def parse_ready(ready):
    _, kind, body = ready.split(" ", 2)
    pose, token = body.rsplit(" ", 1)
    if kind != "ready" or not re.fullmatch("[0-9a-f]{24}", token):
        raise ValueError("Malformed session")
    return vector(json.loads(pose), 12).tolist(), token


def encode(plan, ready):
    # Device-specific limits and Mode 9 support come from the robot's profile.
    validate(plan)
    if plan.get("reference_only") or "token" in plan:
        raise ValueError("Historical or previously transmitted plan")
    q, token = parse_ready(ready)
    if not all(abs(a - b) < 0.035 for a, b in zip(q, plan["start"])):
        raise ValueError("Start pose mismatch")
    return json.dumps(dict(plan, token=token), allow_nan=False)


def grip(cfg, start, side, target):
    if side not in ("left", "right"):
        raise ValueError("Expected left or right")
    return dict(
        name="grip",
        profile=cfg["profile"],
        start=start,
        arm=int(side == "right"),
        parts=[["set_gripper", target]],
    )
