import numpy as np
from src.core.arm6 import OFFSETS
from scipy.spatial.transform import Rotation as R


def rot(ax, a):
    return R.from_euler(ax, a).as_matrix()


def fk(q, arm):
    if arm["base_xyz"] is None or arm["base_rpy"] is None:
        raise ValueError("Missing calibrated base transform")
    a, b, c, d, e, f = q
    A = R.from_euler("xyz", arm["base_rpy"]).as_matrix() @ rot("z", a)
    B = A @ rot("y", b)
    C = A @ rot("y", b + c)
    D = A @ rot("y", b + c + d)
    E = D @ rot("z", e)
    F = E @ rot("x", f)
    return (
        np.array(arm["base_xyz"])
        + A @ OFFSETS[1]
        + B @ OFFSETS[2]
        + C @ OFFSETS[3]
        + D @ OFFSETS[4]
        + E @ OFFSETS[5]
        + F @ arm["tool_xyz"],
        F,
    )
