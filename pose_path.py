"""Quanta X1 Pro link6 in {side}_arm_neutral. No control or network access."""
import math
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.spatial.transform import Rotation

# Joint origins in the local URDF. The neutral frame subtracts FK(q=0).
OFFSETS = np.array([[0,0,0],[.025,0,0],[-.26,0,0],[.2315,0,.075],
                    [.0825,0,.085],[.0395,0,-.0945]])
AXES = np.eye(3)[[2,1,1,1,2,0]]
TOOL = np.array([.217,0,-.010])  # Demo tool point, not the SDK pose origin


_K = []
for _a in AXES:
    _x, _y, _z = _a
    _K.append(np.array([[0., -_z, _y], [_z, 0., -_x], [-_y, _x, 0.]]))
_K2 = [k @ k for k in _K]
_I3 = np.eye(3)


def chain(q):
    rot = _I3
    point = -OFFSETS.sum(axis=0)
    origins, axes = [], []
    for i, (delta, axis, theta) in enumerate(zip(OFFSETS, AXES, q)):
        point = point + rot @ delta
        origins.append(point)
        axes.append(rot @ axis)
        rot = rot @ (_I3 + math.sin(theta) * _K[i] + (1. - math.cos(theta)) * _K2[i])
    jac = np.vstack((np.cross(axes, point - origins).T, np.array(axes).T))
    return point, Rotation.from_matrix(rot), jac


def solve(q, target, orientation, lo, hi):
    # Local continuation only: never jump to a distant IK branch.
    for _ in range(24):
        p,r,j = chain(q)
        error = np.r_[target-p, (orientation*r.inv()).as_rotvec()]
        if np.linalg.norm(error[:3])<2e-6 and np.linalg.norm(error[3:])<2e-5:
            return q
        # Active set: joints already on a limit that would move further out are
        # held fixed and the step is re-solved with the remaining joints.
        free = np.ones(6, bool)
        for _ in range(6):
            cols = j[:, free]
            dq = np.zeros(6)
            dq[free] = np.linalg.solve(cols.T@cols + 1e-8*np.eye(int(free.sum())), cols.T@error)
            blocked = free & (((q<=lo)&(dq<0))|((q>=hi)&(dq>0)))
            if not blocked.any(): break
            free &= ~blocked
            if not free.any(): raise ValueError('末端直线路径不可达或触及关节限位，未下发运动')
        else:
            raise ValueError('末端直线路径不可达或触及关节限位，未下发运动')
        q = np.clip(q + dq/max(1.,np.max(abs(dq))/.04), lo, hi)
    raise ValueError('末端直线路径不可达或触及关节限位，未下发运动')


def solve_relaxed(q, target, orientation, lo, hi, max_tilt=.06, w=.05):
    # Position-priority solve: keeps the position exact and allows a small
    # orientation change when the exact pose is just outside the joint limits
    # (e.g. an arm resting at joint zero on its limit).
    for _ in range(60):
        p,r,j = chain(q)
        pe = (target-p)*1000.
        re = (orientation*r.inv()).as_rotvec()
        if np.linalg.norm(pe)<2e-3 and np.linalg.norm(re)<=max_tilt:
            return q
        err = np.r_[pe, w*re]
        J = j.copy(); J[:3]*=1000.; J[3:]*=w
        free = np.ones(6, bool)
        for _ in range(6):
            cols = J[:,free]
            dq = np.zeros(6)
            dq[free] = np.linalg.solve(cols.T@cols + 1e-8*np.eye(int(free.sum())), cols.T@err)
            blocked = free & (((q<=lo)&(dq<0))|((q>=hi)&(dq>0)))
            if not blocked.any(): break
            free &= ~blocked
            if not free.any(): return None
        else:
            return None
        q = np.clip(q + dq/max(1.,np.max(abs(dq))/.04), lo, hi)
    return None


def plan(q0, target, orientation, limits, speed, angular_speed, joint_speed, stop, min_duration=.05, accel=3.91, validate=True):
    lo,hi = np.array(limits['lower']),np.array(limits['upper'])
    if np.any(q0<lo) or np.any(q0>hi):
        raise ValueError('起点关节超出模型范围，未下发运动')
    p0,r0,_ = chain(q0)
    delta = target-p0

    def build(relaxed=False):
        turn = (orientation*r0.inv()).as_rotvec()
        n = max(20, math.ceil(np.linalg.norm(delta)/.003))
        if not relaxed:
            n = max(n, math.ceil(np.linalg.norm(turn)/.02))
        if n>800:
            raise ValueError('目标超出机械臂工作空间')
        for _ in range(4):
            qs = [q0]
            for u in np.linspace(0,1,n+1)[1:]:
                if stop.is_set():
                    raise InterruptedError('已取消规划')
                if relaxed:
                    q = solve_relaxed(qs[-1],p0+delta*u,orientation,lo,hi)
                    if q is None:
                        raise ValueError('末端直线路径不可达或触及关节限位，未下发运动')
                else:
                    q = solve(qs[-1],p0+delta*u,Rotation.from_rotvec(turn*u)*r0,lo,hi)
                if np.max(abs(q-qs[-1]))>.035:
                    break
                qs.append(q)
            if len(qs)==n+1:
                break
            n *= 2
        else:
            raise ValueError('逆解在奇异点附近不连续，未下发运动')
        path = CubicSpline(np.linspace(0,1,n+1),qs)
        # Bound joint derivatives along the path, including smooth start and stop.
        t = np.linspace(0,1,8*n+1)
        u = t*t*(3-2*t)
        du = 6*t*(1-t)
        v = path(u,1)*du[:,None]
        a = path(u,2)*du[:,None]**2 + path(u,1)*(6-12*t)[:,None]
        end_r = chain(path(1))[1]
        actual_turn = (end_r*r0.inv()).as_rotvec()
        tool_radius = np.linalg.norm(np.cross(actual_turn,r0.apply(TOOL)))
        turn_angle = (orientation*end_r.inv()).magnitude() if relaxed else np.linalg.norm(turn)
        duration = max(min_duration, 1.5*(np.linalg.norm(delta)+tool_radius)/speed,
                       1.5*turn_angle/angular_speed,
                       1.02*np.max(abs(v))/joint_speed, math.sqrt(1.05*np.max(abs(a))/accel))
        if duration>180:
            raise ValueError('规划时间超过 180 秒，请缩短行程')
        # Validate interpolation between IK knots, not just the target.
        check = path(np.linspace(0,1,4*n+1))
        tol = 1e-3 if relaxed else 1e-10
        if np.any(check<lo-tol) or np.any(check>hi+tol) or not np.isfinite(check).all():
            raise ValueError('插值路径越界，未下发运动')
        if validate:
            for i,q in enumerate(check):
                if stop.is_set():
                    raise InterruptedError('已取消规划')
                p,r,_ = chain(q)
                f = i/(4*n)
                if np.linalg.norm(p-(p0+f*delta))>.0002:
                    raise ValueError('轨迹正解核对失败，未下发运动')
                if relaxed:
                    if (orientation*r.inv()).magnitude()>.06:
                        raise ValueError('轨迹姿态偏差过大，未下发运动')
                elif (r.inv()*Rotation.from_rotvec(f*turn)*r0).magnitude()>.001:
                    raise ValueError('轨迹正解核对失败，未下发运动')
        return path, float(duration), check

    try:
        return build(False)
    except ValueError as exc:
        if stop.is_set():
            raise
        try:
            return build(True)
        except ValueError:
            raise exc


def validate_scene(names, samples, other):
    from scene_client import query
    result = query(dict(kind='scene', names=names, samples=samples.tolist(), other=other.tolist()))
    if not len(samples) or result.get('checked') != len(samples):
        raise RuntimeError('MoveIt 未确认完整路径，未下发运动')


def execute(console, job, side, target, orientation, speed, angular_speed, joint_speed, hz, realtime=False):
    import time
    stop = job['stop']
    other = {'left':'right','right':'left'}[side]
    arm = console.hardware['arms'][side]
    peer = console.hardware['arms'][other]
    expected = [f'{side}_arm_joint{i}' for i in range(1,7)]
    if arm['joint_names'] != expected or peer['joint_names'] != [f'{other}_arm_joint{i}' for i in range(1,7)]:
        raise RuntimeError('左右臂关节配置不匹配')
    method = {'left':'LeftArmController/SetJointPositions',
              'right':'RightArmController/SetJointPositions'}[side]
    job.update(phase='planning', side=side, command=method)
    q0 = console.joints(side,wait=5)
    if not realtime:
        stationary = console.joints(other,wait=5)
    if stop.is_set():
        return
    if not realtime:
        measured = console.current_pose(side)
        p0,r0,_ = chain(q0)
        reported = np.array([measured['position'][k] for k in 'xyz'])
        quat = Rotation.from_quat([measured['orientation'].get(k,0) for k in 'xyzw'])
        if not (np.linalg.norm(p0-reported)<.003 and (quat.inv()*r0).magnitude()<.025):
            raise RuntimeError('关节正解与该臂 SDK 位姿不符，请确认机械臂已静止')
    try:
        if realtime:
            path,duration,check = plan(q0,target,orientation,arm,speed,angular_speed,joint_speed,stop,
                                       min_duration=.05,accel=16.0,validate=False)
        else:
            path,duration,check = plan(q0,target,orientation,arm,speed,angular_speed,joint_speed,stop)
    except InterruptedError:
        if stop.is_set():
            return
        raise
    if stop.is_set():
        return
    if not realtime:
        job['phase']='checking_scene'
        validate_scene(expected+peer['joint_names'],check,stationary)
        if stop.is_set():
            return
        console.require_arm_ready(1,[side,other])
        if max(np.max(abs(console.joints(side)-q0)),np.max(abs(console.joints(other)-stationary)))>.006:
            raise RuntimeError('路径检查期间机械臂位置已变化，未发送目标')
    console.log('pose_plan',job_id=job['id'], side=side, command=method,
                target=target.tolist(),target_q=path(1).tolist(),duration=duration,checks=len(check))
    job.update(phase='moving',duration=duration)
    lo,hi = np.array(arm['lower']),np.array(arm['upper'])
    sent = completed = False
    last = q0
    elapsed = 0.
    start = before = time.monotonic()
    settled = None
    settle_wait = 0. if realtime else .2
    try:
        while not stop.is_set():
            now = time.monotonic()
            dt = min(now-before, 1./hz)
            before = now
            current = console.joints(side)
            if not realtime:
                drift = float(np.max(abs(console.joints(other)-stationary)))
                if drift>.02:
                    if sent:
                        console.cancel(emergency=True)
                    raise RuntimeError(f'非目标臂 {other} 关节偏移 {drift:.4f} rad，已中止')
            if stop.is_set() or console.estopped or console.fault or not console.owner:
                stop.set()
                return
            lag = np.max(abs(current-last))
            if not realtime:
                p,r,_ = chain(current)
                commanded,rot,_ = chain(last)
                if lag>.3 or np.linalg.norm(commanded-p)>.05 or (r.inv()*rot).magnitude()>.4:
                    raise RuntimeError('单臂跟随误差过大，已停止')
            if settled is not None:
                if now-settled>=settle_wait:
                    p,r,_ = chain(current)
                    job.update(residual_mm=float(np.linalg.norm(p-target)*1000),
                               residual_angle_deg=math.degrees((r.inv()*orientation).magnitude()),
                               phase='command_sent')
                    completed=True
                    return
                stop.wait(.02)
                continue
            if now-start>duration*3+8:
                raise RuntimeError('单臂跟随超时')
            if lag<.06:
                elapsed += dt
            u = min(1.,elapsed/duration)
            goal = np.clip(path(u*u*(3-2*u)),lo,hi)
            if not np.isfinite(goal).all() or np.max(abs(goal-last))>joint_speed/hz+.0001:
                raise RuntimeError('单臂关节指令不连续')
            if stop.is_set():
                return
            console.rpc(method,{'positions':goal.tolist()},.4)
            sent=True
            last=goal
            job['progress']=u
            if u>=1:
                settled=time.monotonic()
                job['phase']='checking_feedback'
            stop.wait(max(0.,now+1./hz-time.monotonic()))
    finally:
        if sent and not completed and not console.estopped and console.owner and not console.fault:
            hold=console.joints(side)
            if np.all((hold>=lo)&(hold<=hi)):
                console.rpc(method,{'positions':hold.tolist()},.4)
