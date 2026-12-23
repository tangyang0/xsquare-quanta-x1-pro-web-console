import numpy as np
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
        + A @ [0.025, 0, 0]
        + B @ [-0.26, 0, 0]
        + C @ [0.2315, 0, 0.075]
        + D @ [0.0825, 0, 0.085]
        + E @ [0.0395, 0, -0.0945]
        + F @ arm["tool_xyz"],
        F,
    )
