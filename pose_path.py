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


def chain(q):
    rot = np.eye(3)
    point = -OFFSETS.sum(axis=0)
    origins, axes = [], []
    for delta, axis, theta in zip(OFFSETS, AXES, q):
        point = point + rot @ delta
        origins.append(point)
        axes.append(rot @ axis)
        rot = rot @ Rotation.from_rotvec(axis * theta).as_matrix()
    jac = np.vstack((np.cross(axes, point - origins).T, np.array(axes).T))
    return point, Rotation.from_matrix(rot), jac


def solve(q, target, orientation, lo, hi):
    # Local continuation only: never jump to a distant IK branch.
    for _ in range(24):
        p,r,j = chain(q)
        error = np.r_[target-p, (orientation*r.inv()).as_rotvec()]
        if np.linalg.norm(error[:3])<2e-6 and np.linalg.norm(error[3:])<2e-5:
            return q
        dq = np.linalg.solve(j.T@j + 1e-8*np.eye(6), j.T@error)
        q = np.clip(q + dq/max(1.,np.max(abs(dq))/.04), lo, hi)
    raise ValueError('末端直线路径不可达或触及关节限位，未下发运动')


def plan(q0, target, orientation, limits, speed, angular_speed, joint_speed, stop):
    lo,hi = np.array(limits['lower']),np.array(limits['upper'])
    if np.any(q0<lo) or np.any(q0>hi):
        raise ValueError('起点关节超出模型范围，未下发运动')
    p0,r0,_ = chain(q0)
    delta = target-p0
    turn = (orientation*r0.inv()).as_rotvec()
    n = max(20, math.ceil(np.linalg.norm(delta)/.003), math.ceil(np.linalg.norm(turn)/.02))
    if n>800:
        raise ValueError('目标超出机械臂工作空间')
    for _ in range(4):
        qs = [q0]
        for u in np.linspace(0,1,n+1)[1:]:
            if stop.is_set():
                raise InterruptedError('已取消规划')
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
    tool_radius = np.linalg.norm(np.cross(turn,r0.apply(TOOL)))
    duration = max(.5, 1.5*(np.linalg.norm(delta)+tool_radius)/speed,
                   1.5*np.linalg.norm(turn)/angular_speed,
                   1.02*np.max(abs(v))/joint_speed, math.sqrt(1.05*np.max(abs(a))/3.91))
    if duration>180:
        raise ValueError('规划时间超过 180 秒，请缩短行程')
    # Validate interpolation between IK knots, not just the target.
    check = path(np.linspace(0,1,4*n+1))
    if np.any(check<lo-1e-10) or np.any(check>hi+1e-10) or not np.isfinite(check).all():
        raise ValueError('插值路径越界，未下发运动')
    for i,q in enumerate(check):
        if stop.is_set():
            raise InterruptedError('已取消规划')
        p,r,_ = chain(q)
        f = i/(4*n)
        if np.linalg.norm(p-(p0+f*delta))>.0002 or (r.inv()*Rotation.from_rotvec(f*turn)*r0).magnitude()>.001:
            raise ValueError('轨迹正解核对失败，未下发运动')
    return path, float(duration), check


def validate_scene(names, samples, other):
    import json
    import subprocess
    from pathlib import Path
    script = Path(__file__).with_name('ros_pose_check.py').read_text()
    payload = json.dumps(dict(names=names, samples=samples.tolist(), other=other.tolist()), allow_nan=False)
    try:
        run = subprocess.run(['docker','exec','-i','ex001-sdk_server-1','/opt/xr/setup_env.sh',
                              'python3','-c',script],input=payload,capture_output=True,text=True,timeout=15)
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError('MoveIt 路径检查超时，未下发运动') from exc
    results = [json.loads(s) for s in run.stdout.splitlines() if s.startswith('{')]
    if run.returncode or not results or results[-1].get('checked') != len(samples):
        detail = results[-1] if results else run.stderr[-220:]
        raise RuntimeError('MoveIt 未确认路径有效，未下发运动：'+str(detail))


def execute(console, job, side, target, orientation, speed, angular_speed, joint_speed, hz):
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
    stationary = console.joints(other,wait=5)
    if stop.is_set():
        return
    measured = console.current_pose(side)
    p0,r0,_ = chain(q0)
    reported = np.array([measured['position'][k] for k in 'xyz'])
    quat = Rotation.from_quat([measured['orientation'].get(k,0) for k in 'xyzw'])
    if not (np.linalg.norm(p0-reported)<.003 and (quat.inv()*r0).magnitude()<.025):
        raise RuntimeError('关节正解与该臂 SDK 位姿不符，请确认机械臂已静止')
    try:
        path,duration,check = plan(q0,target,orientation,arm,speed,angular_speed,joint_speed,stop)
    except InterruptedError:
        if stop.is_set():
            return
        raise
    if stop.is_set():
        return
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
    try:
        while not stop.is_set():
            now = time.monotonic()
            dt = min(now-before, 1./hz)
            before = now
            current = console.joints(side)
            drift = float(np.max(abs(console.joints(other)-stationary)))
            if drift>.02:
                if sent:
                    console.cancel(emergency=True)
                raise RuntimeError(f'非目标臂 {other} 关节偏移 {drift:.4f} rad，已中止')
            if stop.is_set() or console.estopped or console.fault or not console.owner:
                stop.set()
                return
            lag = np.max(abs(current-last))
            p,r,_ = chain(current)
            commanded,rot,_ = chain(last)
            if lag>.3 or np.linalg.norm(commanded-p)>.05 or (r.inv()*rot).magnitude()>.4:
                raise RuntimeError('单臂跟随误差过大，已停止')
            if settled is not None:
                if now-settled>=.5:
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
