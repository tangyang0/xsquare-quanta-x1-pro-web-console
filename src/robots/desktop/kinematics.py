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


TCP_AXES = ("X", "Y", "Z", "RX", "RY", "RZ")


def tcp_delta(axis, value):
    if axis not in TCP_AXES or type(value) not in (int, float):
        raise ValueError("末端点动参数无效")
    i = TCP_AXES.index(axis)
    if not 0.1 <= abs(value) <= float(np.finfo(float).max):
        raise ValueError("末端步长无效")
    delta = np.zeros(6)
    delta[i] = value / 1000 if i < 3 else np.deg2rad(value)
    return delta


def tcp_change(start, end, arm):
    p, a = fk(start, arm)
    t, b = fk(end, arm)
    return np.r_[t - p, R.from_matrix(b @ a.T).as_rotvec()]


def tcp_jog(start, arm, axis, value):
    """Local IK in the workcell frame. Rotate about the calibrated TCP."""
    from src.core.arm6 import AXES

    delta = tcp_delta(axis, value)
    q = np.array(start, dtype=float)
    lo, hi = np.array(arm["lower"]), np.array(arm["upper"])
    if not np.isfinite(q).all() or np.any(q < lo) or np.any(q > hi):
        raise ValueError("起始关节位置超限")
    p0, r0 = fk(q, arm)
    knots = []
    # Bound work by the physical reach and total joint travel before sampling.
    if len(axis) == 1:
        reach = sum(np.linalg.norm(x) for x in OFFSETS) + np.linalg.norm(
            arm["tool_xyz"]
        )
        if np.linalg.norm(p0 + delta[:3] - arm["base_xyz"]) > reach:
            raise ValueError("末端目标超出机械臂可达范围")
    elif abs(value) > np.rad2deg(sum(hi - lo)):
        raise ValueError("旋转超出关节行程")
    count = int(np.ceil(abs(value) * (1 if len(axis) == 1 else 2)))
    window = 5 if len(axis) == 1 else 4
    for index in range(1, count + 1):
        fraction = index / count
        target = p0 + fraction * delta[:3]
        rotation = R.from_rotvec(fraction * delta[3:]).as_matrix() @ r0
        prev = q
        for _ in range(18):
            p, r = fk(q, arm)
            error = np.r_[target - p, R.from_matrix(rotation @ r.T).as_rotvec()]
            if np.linalg.norm(error[:3]) < 2e-6 and np.linalg.norm(error[3:]) < 2e-5:
                break
            origin = np.array(arm["base_xyz"])
            basis = R.from_euler("xyz", arm["base_rpy"]).as_matrix()
            columns = []
            for offset, local_axis, angle in zip(OFFSETS, AXES, q, strict=True):
                origin = origin + basis @ offset
                direction = basis @ local_axis
                columns.append(np.r_[np.cross(direction, p - origin), direction])
                basis = basis @ R.from_rotvec(local_axis * angle).as_matrix()
            jac = np.array(columns).T
            dq = np.linalg.solve(jac.T @ jac + 1e-8 * np.eye(6), jac.T @ error)
            q = np.clip(q + dq / max(1, np.max(abs(dq)) / 0.025), lo, hi)
        else:
            raise ValueError("末端点动不可达或触及关节限位，未执行")
        # Reject local jumps at every point, including across segment boundaries.
        anchor = start if index <= window else knots[index - window - 1]
        if np.max(abs(q - prev)) > 0.035 or np.max(abs(q - anchor)) > 0.10:
            raise ValueError("末端点动需要过大关节变化，请调整姿态")
        knots.append(q.tolist())
    return knots
