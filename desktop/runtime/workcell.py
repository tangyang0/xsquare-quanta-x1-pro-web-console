"""Shared desktop deployment checks. Does not start a controller."""

import hashlib
import json
import subprocess
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parent


def endpoint(c):
    if not c.get("desktop_workcell"):
        return "/check_state_validity"
    if c["profile"] != "desktop":
        raise ValueError("Workcell configured on a different model")
    data = (ROOT / "config/workcell.local.json").read_bytes()
    version = hashlib.sha256(
        data + (ROOT / "robot_sdk/model_service.py").read_bytes()
    ).hexdigest()[:16]
    return f"/quanta_desktop/workcell_{version}/check_state_validity"


def geometry(c):
    d = json.loads((ROOT / "config/workcell.local.json").read_text())
    if not c.get("device_sn") or d["device_sn"] != c["device_sn"]:
        raise ValueError("Workcell serial mismatch")
    for side, arm in c["arms"].items():
        a = d["arms"][side]
        offset = Rotation.from_euler("xyz", a["base_rpy"]).apply([0.0, 0.0, 0.1155])
        if not np.allclose(
            np.array(a["mount_xyz"]) + offset, a["base_xyz"], rtol=0, atol=1e-6
        ):
            raise ValueError("Mount / kinematics inconsistency")
        if any(
            not np.allclose(arm[k], a[k], rtol=0, atol=1e-7)
            for k in ("base_rpy", "base_xyz")
        ):
            raise RuntimeError("Workcell and live bases differ")
    return d


def audit(c, start, positions, grips=None):
    if not len(positions):
        raise ValueError("Empty collision audit")
    data = {
        "left_start": list(start[:6]),
        "right_start": list(start[6:]),
        "positions": positions,
        "arms": c["arms"],
        "endpoint": endpoint(c),
        "grips": grips,
    }
    cmd = [
        "docker",
        "exec",
        "-i",
        c["containers"]["tools"],
        "bash",
        "-lc",
        'source /opt/xr/bot/setup.bash && exec python3 -c "$1"',
        "check",
        (ROOT / "check_path.py").read_text(),
    ]
    subprocess.run(
        cmd, input=json.dumps(data, allow_nan=False), text=True, check=True, timeout=50
    )
