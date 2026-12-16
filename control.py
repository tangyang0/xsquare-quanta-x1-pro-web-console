"""Explicit operator ownership, bounded motion jobs and a server-side drive watchdog."""
import collections
import fcntl
import json
import math
import os
import secrets
import subprocess
import threading
import time
import uuid
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
from sdk import RobotSDK, ROOT
from controllers import controller_snapshot, controller_ready
from lift_trajectory import run_lift_trajectory, LiftTrajectoryError
from telemetry import Telemetry, TOPICS as TELEMETRY_TOPICS


def finite(value, lo, hi):
    value = float(value)
    if not math.isfinite(value) or not lo <= value <= hi:
        raise ValueError(f'数值必须在 {lo}～{hi} 之间')
    return value


def angle(pose):
    q = pose['orientation']
    return Rotation.from_quat([q.get(k,0) for k in ('x','y','z','w')])


SKYDIVE_HZ = 200
SKYDIVE_ACCEL = 3.91
# Demo travels 0.275 SDK units during the 400 ms interpolation phase.
SKYDIVE_GRIP_RATE = .275 / .4


def wait_tick(job, start):
    # Skip missed deadlines instead of queuing bursts of setpoints.
    now = time.monotonic()
    tick = int((now - start) * SKYDIVE_HZ) + 1
    job['stop'].wait(max(0, start + tick / SKYDIVE_HZ - now))


def joint_timing(distance, speed):
    # Symmetric trapezoid, triangular for short moves.
    ramp = min(speed / SKYDIVE_ACCEL, math.sqrt(distance / SKYDIVE_ACCEL))
    total = max(.5, 2 * ramp, distance / speed + ramp)
    return total, ramp


def joint_fraction(t, total, ramp):
    if t >= total:
        return 1.
    if not ramp:
        return t / total
    if t < ramp:
        return t*t / (2*ramp*(total-ramp))
    if t > total-ramp:
        return 1 - (total-t)**2 / (2*ramp*(total-ramp))
    return (t-ramp/2) / (total-ramp)


class Console:
    def __init__(self, sdk=None):
        self.sdk = sdk or RobotSDK()
        self.hardware = json.loads((ROOT/'hardware.json').read_text())
        self.stop = threading.Event()
        self.lock = threading.RLock()
        self.owner = None
        self.reclaim_after_recovery = False
        self.filelock = None
        self.feedback = None
        self.last_lease = 0
        self.job = None
        self.estopped = False
        self.recovery_only = False
        self.fault = None
        self.drive = {'x':0., 'yaw':0., 'until':0., 'enabled':False, 'active':False}
        self.events = collections.deque(maxlen=200)
        self.state = {'connected':False, 'readings':{}, 'errors':{}}
        self.telemetry = None
        self.telemetry_lock = threading.Lock()
        self._view_until = {}
        self._poll_last = {}
        self._poll_wakeup = threading.Event()
        self.pool = ThreadPoolExecutor(max_workers=8)
        (ROOT/'logs').mkdir(exist_ok=True)
        self.threads = [threading.Thread(target=target,daemon=True)
                        for target in (self.watch, self.poll, self.sdk_heartbeat)]
        for t in self.threads: t.start()

    def log(self, kind, **data):
        item = {'id':time.time_ns(), 'time':time.time(), 'kind':kind, **data}
        with self.lock:
            self.events.append(item)
            with (ROOT/'logs/audit.jsonl').open('a') as f:
                f.write(json.dumps(item,ensure_ascii=False)+'\n')
        return item

    def rpc(self, key, data=None, timeout=2):
        return self.sdk.invoke(key, data or {}, timeout)

    def status(self, token='', page='all'):
        with self.lock:
            if page not in ('all','overview','chassis','lift-head','arms','modes','sensors','sdk','logs'):page='overview'
            self._view_until[page]=time.monotonic()+4
            self._poll_wakeup.set()
            return {**self.state, 'connected':bool(self.state.get('connected') and time.time()-self.state.get('sample_time',0)<3),
                    'telemetry_paused':not self.owner and time.time()-self.state.get('sample_time',0)>=3, 'owned':self.owner is not None, 'mine':bool(token and token==self.owner),
                    'reclaim_after_recovery':bool(token and token==self.owner and self.reclaim_after_recovery),
                    'lease_seconds':max(0,10-(time.monotonic()-self.last_lease)) if self.owner else 0,
                    'recovery_only':self.recovery_only, 'estopped':self.estopped or self.state.get('readings',{}).get('health',{}).get('safety',{}).get('emergency_stop_active',False), 'fault':self.fault, 'drive':{k:v for k,v in self.drive.items() if k!='until'},
                    'job':{k:v for k,v in (self.job or {}).items() if k not in ('stop','thread')},
                    'limits':self.hardware['arms'], 'sdk_methods':len(self.sdk.methods), 'time':time.time()}

    def claim(self):
        with self.lock:
            if self.owner:
                raise RuntimeError('已有浏览器接管控制，请先释放或等待其断连')
            path = Path.home()/'.dreamlabs/arms.lock'
            path.parent.mkdir(exist_ok=True)
            self.filelock = path.open('a+')
            acquired=False
            try:
                fcntl.flock(self.filelock,fcntl.LOCK_EX|fcntl.LOCK_NB)
                acquired=True
                self.filelock.seek(0);self.filelock.truncate()
                self.filelock.write(f'{os.getpid()} quanta-console web control\n');self.filelock.flush()
                # Only an explicit take-control click enters SDK mode.
                self.owner = secrets.token_urlsafe(32)
                self.reclaim_after_recovery = False
                self._poll_wakeup.set()
                self.last_lease = time.monotonic()
                self.fault = None
                beat=self.rpc('State/HeartBeat', {'client_id':'quanta-console'}, 1)
                if not beat.get('success',False):raise RuntimeError('SDK拒绝建立心跳会话')
                health=self.rpc('RobotStatus/GetRobotStatus')
                if 'json' in health:health=json.loads(health['json'])
                emergency=health.get('safety',{}).get('emergency_stop_active')
                if type(emergency) is not bool:raise RuntimeError('无法确认原厂急停状态，未准备运动控制')
                self.recovery_only=bool(self.estopped or emergency)
                if self.recovery_only:
                    self.estopped=True
                    self.log('control_recovery_session',reason='急停期间仅建立恢复会话，不切换工作/运动模式')
                else:
                    self.prepare_motion_control()
                    self.last_lease=time.monotonic()
            except BaseException as exc:
                self.owner = None
                self.recovery_only = False
                if acquired:
                    self.filelock.seek(0);self.filelock.truncate();self.filelock.flush()
                self.filelock.close(); self.filelock=None
                if isinstance(exc,BlockingIOError):
                    raise RuntimeError('机械臂正被另一控制程序占用，请先停止或释放该程序后再接管网页') from None
                raise
            self.log('control_acquired')
            return self.owner

    def prepare_motion_control(self, check=lambda: None):
        check()
        self.rpc('System/SetWorkMode', {'mode':3}, 10)
        states = self.set_manipulator_mode(1, check=check)['controllers']
        required = ('left_arm_joint_controller', 'right_arm_joint_controller',
                    'left_gripper_controller', 'right_gripper_controller')
        lift = ('lift_absolute_movej_controller', 'lift_joint_trajectory_controller')
        missing = [name+'='+states.get(name,'missing') for name in required if states.get(name)!='active']
        if not any(states.get(name)=='active' for name in lift):
            missing.append(' / '.join(name+'='+states.get(name,'missing') for name in lift))
        if missing:
            raise RuntimeError('运动控制器未就绪：'+', '.join(missing))
        check()
        sampled_at = time.time()
        health = self.rpc('RobotStatus/GetRobotStatus')
        if 'json' in health:
            health = json.loads(health['json'])
        if (health.get('execution',{}).get('operation_mode')!='sdk'
                or health.get('safety',{}).get('emergency_stop_active') is not False):
            raise RuntimeError('原厂尚未确认 SDK 模式运行且急停已解除')
        check()
        self.log('control_prepared', mode=1, controllers={name:states.get(name) for name in (*required,*lift)})
        return health, sampled_at

    def require(self, token, *, allow_estop=False):
        with self.lock:
            if not token or token != self.owner or time.monotonic()-self.last_lease > 10:
                raise PermissionError('请先接管控制；连接中断后需要重新接管')
            if self.fault:
                raise RuntimeError('SDK控制会话异常，请释放后重新接管：'+self.fault)
            if not allow_estop and self.recovery_only:
                raise RuntimeError('当前控制器尚未就绪，请通过“整机使能 / 恢复”恢复正常控制')
            if not allow_estop and (self.estopped or self.state.get('readings',{}).get('health',{}).get('safety',{}).get('emergency_stop_active',False)):
                raise RuntimeError('当前已急停，请先恢复急停')
            self.last_lease = time.monotonic()

    def keepalive(self, token):
        with self.lock:
            if not token or token!=self.owner:
                raise PermissionError('控制会话已失效')
            self.last_lease = time.monotonic()

    def native_feedback(self):
        with self.lock:
            if self.feedback is None:
                from native_feedback import Feedback
                self.feedback = Feedback()
            return self.feedback

    def joints(self, side, wait=0):
        data = self.native_feedback().read('/'+side+'_arm/joint_states',wait=wait)
        names = self.hardware['arms'][side]['joint_names']
        if set(data['names'])!=set(names): raise RuntimeError('关节反馈名称不一致')
        q=np.array([data['positions'][data['names'].index(n)] for n in names])
        if not np.isfinite(q).all(): raise RuntimeError('关节反馈无效')
        return q

    def require_mode(self, mode):
        actual = self.rpc('RobotControl/GetManipulatorControlMode')['mode']
        if actual!=mode: raise RuntimeError('请先在模式面板切换为'+('关节位置模式' if mode==1 else '末端位姿模式'))

    def set_manipulator_mode(self, mode, check=lambda: None):
        check()
        self.rpc('RobotControl/SetManipulatorControlMode',{'mode':mode},10)
        states=controller_snapshot(force=True)
        repaired=False
        if not controller_ready(states,mode):
            # SDK can retain a stale enum after factory Homing. Force its own
            # normal transition; do not switch ROS controllers behind the SDK.
            alternate=1 if mode==0 else 0
            check()
            self.rpc('RobotControl/SetManipulatorControlMode',{'mode':alternate},10)
            check()
            self.rpc('RobotControl/SetManipulatorControlMode',{'mode':mode},10)
            states=controller_snapshot(force=True);repaired=True
        if not controller_ready(states,mode):
            raise RuntimeError('SDK模式已设置，但实际控制器仍未激活；未发送运动目标。'+str(states))
        self.log('controller_mode_verified',mode=mode,repaired=repaired)
        return {'is_success':True,'controller_verified':True,'repaired':repaired,'controllers':states}

    def require_arm_ready(self, mode, sides):
        self.require_mode(mode)
        states=controller_snapshot(force=True)
        if not controller_ready(states,mode,sides):
            names=', '.join(s+'_arm_joint_controller='+states.get(s+'_arm_joint_controller','missing') for s in sides)
            raise RuntimeError('SDK模式编号与实际控制器不一致。请点击“应用关节模式”或“应用末端模式”重新切换。'+names)

    def cancel(self, emergency=False):
        errors=[]
        with self.lock:
            job=self.job
            if job and job['state']=='running':
                job['stop'].set()
                if job['kind'] in ('factory-home','motor-recovery','dual-arm-home'):
                    emergency=True
            if emergency:
                self.estopped = True
                self.drive['enabled'] = False
            try: self.stop_drive()
            except Exception as e: errors.append(str(e))
        try:
            if emergency:
                self.rpc('RobotControl/EmergencyStop',timeout=3)
            elif self.owner and 'Navigation/CancelNavigation' in self.sdk.methods:
                self.rpc('Navigation/CancelNavigation',timeout=1)
        except Exception as e: errors.append(str(e))
        self.log('emergency_stop' if emergency else 'motion_stop', errors=errors)
        if errors: raise RuntimeError('；'.join(errors))

    def release(self):
        try: self.cancel()
        except Exception: pass
        with self.lock:
            job=self.job
        if job and job.get('thread') and job['thread']!=threading.current_thread():
            native_job = job.get('kind') in ('lift','motor-recovery','dual-arm-home')
            job['thread'].join(timeout=8 if native_job else 3)
            if native_job and job['thread'].is_alive():
                # Native ROS goals outlive their HTTP request. Keep the shared
                # ownership lock until cancellation/emergency stop is confirmed.
                self.cancel(emergency=True)
                raise RuntimeError('任务停止尚未确认，暂不释放控制锁，请稍后重试')
        with self.lock:
            self.owner=None
            self.recovery_only=False
            self.drive.update(enabled=False,active=False)
            if self.feedback:
                self.feedback.close();self.feedback=None
            if self.filelock:
                self.filelock.seek(0);self.filelock.truncate();self.filelock.flush()
                self.filelock.close();self.filelock=None
        self.log('control_released')

    def start_job(self, name, worker, *, allow_estop=False):
        with self.lock:
            if self.recovery_only and not (allow_estop and name=='motor-recovery'):raise PermissionError('恢复会话不能执行运动任务，请先完成整机恢复')
            if not self.owner or self.fault or (self.estopped and not (allow_estop and name=='motor-recovery')):raise PermissionError('控制会话已失效或机器人已急停')
            if self.drive['active'] and name!='motor-recovery':raise RuntimeError('请先停止底盘遥控')
            if self.job and self.job['state']=='running': raise RuntimeError('已有运动任务执行中，请先停止')
            job={'id':uuid.uuid4().hex,'kind':name,'state':'running','progress':0.,'stop':threading.Event(),
                 'started':time.time(),'error':None}
            if name=='motor-recovery':
                job['initial_emergency']=bool(self.state.get('readings',{}).get('health',{}).get('safety',{}).get('emergency_stop_active',False))
            self.job=job
            def run():
                try:
                    worker(job)
                    job['state']='cancelled' if job['stop'].is_set() else 'succeeded'
                    if name=='motor-recovery' and job['state']=='succeeded':
                        self.reclaim_after_recovery = True
                except Exception as e:
                    job.update(state='failed',error=str(e));self.log('job_failed',job=name,error=str(e))
                finally:
                    job['finished']=time.time()
                    self.log('job_finished',job=name,state=job['state'])
            job['thread']=threading.Thread(target=run,daemon=True)
            job['thread'].start()
        self.log('job_started',job=name)
        return {'job_id':job['id']}

    def require_motion_controller(self, names, label):
        states=controller_snapshot(force=True)
        if not any(states.get(name)=='active' for name in names):
            detail=', '.join(name+'='+states.get(name,'missing') for name in names)
            raise RuntimeError(label+'控制器未激活，未发送运动目标。请先通过原厂控制流程应用控制模式；恢复使能不等于激活运动控制器。'+detail)

    def lift(self, target, speed=.05):
        target=finite(target,0,.78);speed=finite(speed,.002,.10)
        self.require_motion_controller(('lift_absolute_movej_controller','lift_joint_trajectory_controller'),'升降')
        def work(job):
            job.update(target=target,speed=speed,phase='native_trajectory')
            try:
                result=run_lift_trajectory(target,speed,job['stop'],job.update)
                job.update({k:v for k,v in result.items() if k not in ('event','cancelled')})
                self.log('lift_trajectory_finished',target=target,speed=speed,
                         cancelled=result.get('cancelled',False),actual=result.get('actual'),
                         residual_mm=result.get('residual_mm'))
            except LiftTrajectoryError as exc:
                if exc.uncertain_motion:
                    # A lost helper must never leave an unmonitored native goal running.
                    self.cancel(emergency=True)
                raise
        return self.start_job('lift',work)

    def move_joints(self, sides, targets, speed=math.radians(5), *, skydive=False):
        self.require_arm_ready(1,sides);speed=finite(speed,math.radians(.2),1.12 if skydive else math.radians(30))
        if len(sides)!=len(targets) or len(set(sides))!=len(sides):raise ValueError('机械臂与目标数量不匹配')
        for side,q in zip(sides,targets):
            info=self.hardware['arms'][side]
            if len(q)!=6: raise ValueError('每臂需要6个关节值')
            for i,v in enumerate(q): finite(v,info['lower'][i],info['upper'][i])
        def work(job):
            initial=[self.joints(s,wait=5) for s in sides]
            distance=max(float(np.max(np.abs(np.array(q)-p))) for p,q in zip(initial,targets))
            duration,ramp=joint_timing(distance,speed) if skydive else (max(.5,distance/speed),0)
            elapsed=0.
            start=time.monotonic();previous=start;a=0.;last_goals=initial;last_log=0;completed=False
            job['request']={'sides':sides,'targets':targets,'speed_rad_s':speed}
            try:
                while not job['stop'].is_set():
                    now=time.monotonic();dt=min(.1,max(0,now-previous));previous=now
                    measured=[self.joints(side) for side in sides]
                    lag=max(float(np.max(np.abs(goal-cur))) for goal,cur in zip(last_goals,measured))
                    if lag<.06:
                        elapsed += min(dt,.01) if skydive else dt
                        a=joint_fraction(elapsed,duration,ramp)
                    if now-start>max(15,duration*3+8):raise RuntimeError('机械臂响应过慢或受阻，已停止；请检查实际控制器和现场')
                    goals=[]
                    for side,p,q,current in zip(sides,initial,targets,measured):
                        goal=p+(np.array(q)-p)*a;goals.append(goal)
                        if np.max(np.abs(goal-current))>.3:
                            j=int(np.argmax(np.abs(goal-current)))
                            raise RuntimeError(f'{side} J{j+1}跟随误差{math.degrees(abs(goal[j]-current[j])):.2f}°超过17.19°；目标{math.degrees(goal[j]):.2f}°，实测{math.degrees(current[j]):.2f}°')
                        self.rpc(side.title()+'ArmController/SetJointPositions',{'positions':goal.tolist()},.4)
                    last_goals=goals;job['progress']=a
                    if now-last_log>.2:
                        self.log('joint_sample',job_id=job['id'],sides=sides,target=[v.tolist() for v in goals],measured=[v.tolist() for v in measured],speed_rad_s=speed)
                        last_log=now
                    if a==1: break
                    if skydive: wait_tick(job,start)
                    else: job['stop'].wait(.05)
                if not job['stop'].is_set():
                    job['phase']='checking_feedback'
                    # Sending the requested trajectory and exact motor arrival are
                    # different. Normal impedance/friction residuals are telemetry,
                    # not command failures. Keep the final target active.
                    settled_at=time.monotonic()
                    while not job['stop'].is_set():
                        differences=[np.array(goal)-self.joints(side) for side,goal in zip(sides,targets)]
                        worst=max(float(np.max(np.abs(d))) for d in differences)
                        job['max_error_deg']=math.degrees(worst)
                        job['residual_deg']={side:np.degrees(error).tolist() for side,error in zip(sides,differences)}
                        if worst>.3:raise RuntimeError('关节严重跟随误差超过0.3rad，已停止')
                        if time.monotonic()-settled_at>=.5:
                            completed=True;job['phase']='command_sent';break
                        job['stop'].wait(.05)
            finally:
                if not completed and not self.estopped:
                    for side in sides:
                        self.rpc(side.title()+'ArmController/SetJointPositions',{'positions':self.joints(side).tolist()},.4)
        return self.start_job('joints',work)

    def home_dual_arms(self):
        source = (ROOT/'ros_dual_arm_home.py').read_text()
        command = ['docker', 'exec', '-i', 'ex001-robot_client-1', 'bash', '-c',
                   'source /opt/xr/bot/setup.bash && exec python3 -u -c "$1"',
                   'quanta-console', source]

        def work(job):
            stop = job['stop']
            if stop.is_set():
                return
            job['phase'] = 'vendor_homing'
            with subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                                  stderr=subprocess.PIPE, text=True) as child:
                deadline = time.monotonic() + 130
                while child.poll() is None and not stop.wait(.1) and time.monotonic() < deadline:
                    pass
                if child.poll() is None:
                    child.stdin.close()
                    child.stdin = None
                    try:
                        child.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        child.kill()
                _, error = child.communicate()
            if child.returncode != 0:
                cancelled = stop.is_set()
                if child.returncode != 11:
                    with self.lock:
                        self.estopped = True
                    self.cancel(emergency=True)
                if not cancelled:
                    raise RuntimeError(error.strip()[-600:] or '原厂双臂回零未确认完成')
                return
            if stop.is_set():
                return
            job.update(phase='restoring_joint_control', progress=.9)
            try:
                self.set_manipulator_mode(1)
            except Exception as exc:
                raise RuntimeError('双臂已回零，恢复网页关节模式失败：'+str(exc)) from exc
            finally:
                if stop.is_set():
                    self.cancel(emergency=True)
            job['progress'] = 1

        with self.lock:
            motion = self.state.get('readings', {}).get('health', {}).get('motion', {})
            if self.drive['active'] or motion.get('is_moving') or motion.get('is_navigating'):
                raise RuntimeError('请先停止底盘运动和导航，再执行双臂回零')
            return self.start_job('dual-arm-home', work)

    def current_pose(self, side):
        value=self.rpc(side.title()+'ArmController/GetEndPose')
        header=value.get('header',{});stamp=header.get('stamp',{})
        age=time.time()-(stamp.get('sec',0)+stamp.get('nanosec',0)/1e9)
        if not -.1 <= age < .2 or header.get('frame_id')!=side+'_arm_neutral':
            raise RuntimeError('末端位姿反馈过期或坐标系不一致')
        return value['pose']

    def move_pose(self, side, xyz, rpy, speed=.025, angular_speed=math.radians(10), *, skydive=False):
        self.require_arm_ready(0,[side])
        speed=finite(speed,.002,.30 if skydive else .05)
        angular_speed=finite(angular_speed,math.radians(1),1.0 if skydive else math.radians(20))
        for v in xyz: finite(v,-1.2,1.2)
        for v in rpy: finite(v,-math.pi,math.pi)
        if len(xyz)!=3 or len(rpy)!=3: raise ValueError('位置和姿态均需要3项')
        service=side.title()+'ArmController'
        initial=self.current_pose(side);p=initial['position']
        p0=np.array([p[k] for k in ('x','y','z')]);p1=np.array(xyz)
        r0=angle(initial);r1=Rotation.from_euler('xyz',rpy)
        seconds=max(.5,np.linalg.norm(p1-p0)/speed,(r0.inv()*r1).magnitude()/angular_speed)
        if seconds>180: raise ValueError('单次末端运动过大，请分段操作')
        slerp=Slerp([0,1],Rotation.from_quat([r0.as_quat(),r1.as_quat()]))
        def work(job):
            self.joints(side, wait=5)
            start=time.monotonic();completed=False;sent=False
            try:
                while not job['stop'].is_set():
                    a=min(1,(time.monotonic()-start)/seconds)
                    self.joints(side)
                    measured=self.current_pose(side)
                    actual=np.array([measured['position'][k] for k in ('x','y','z')])
                    pos=p0+(p1-p0)*a;quat=slerp([a]).as_quat()[0]
                    if np.linalg.norm(pos-actual)>.05: raise RuntimeError('末端跟随误差超过50mm')
                    if (angle(measured).inv()*slerp([a])[0]).magnitude()>.4: raise RuntimeError('末端角度跟随误差超过0.4rad')
                    if job['stop'].is_set():return
                    self.rpc(service+'/SetEndPose',{'position':dict(zip(('x','y','z'),pos)),
                             'orientation':dict(zip(('x','y','z','w'),quat))},.4)
                    sent=True
                    job['progress']=a
                    if a==1: break
                    if skydive: wait_tick(job,start)
                    else: job['stop'].wait(.05)
                if not job['stop'].is_set():
                    until=time.monotonic()+.5
                    while not job['stop'].is_set():
                        value=self.current_pose(side)
                        actual=np.array([value['position'][k] for k in ('x','y','z')])
                        distance=float(np.linalg.norm(actual-p1));rotation=float((angle(value).inv()*r1).magnitude())
                        job['residual_mm']=distance*1000;job['residual_angle_deg']=math.degrees(rotation)
                        if distance>.05 or rotation>.4:raise RuntimeError('末端严重跟随误差超过50mm / 0.4rad，已停止')
                        if time.monotonic()>=until:
                            completed=True;job['phase']='command_sent';break
                        job['stop'].wait(.05)
            finally:
                if sent and not completed and not self.estopped:
                    self.rpc(service+'/SetEndPose',self.current_pose(side),.5)
        return self.start_job('pose-'+side,work)

    def gripper(self, side, target, speed=None, *, skydive=False):
        info=self.hardware['arms'][side];target=finite(target,info['gripper_closed_rad'],info['gripper_open_rad'])
        travel = info['gripper_open_rad'] - info['gripper_closed_rad']
        speed = finite(min(.5, .30 * travel) if speed is None else speed, .01, SKYDIVE_GRIP_RATE if skydive else .5)
        self.require_motion_controller((side+'_gripper_controller',),'左夹爪' if side=='left' else '右夹爪')
        service=side.title()+'GripperController'
        def work(job):
            initial=self.rpc(service+'/GetPosition')['position']
            duration=max(.4 if skydive else .2,abs(target-initial)/speed)
            start=time.monotonic()
            while not job['stop'].is_set():
                a=min(1,(time.monotonic()-start)/duration)
                if skydive:
                    a=a*a*(3-2*a)
                self.rpc(service+'/SetPosition',{'position':initial+(target-initial)*a},.4)
                job['progress']=a
                if a==1: break
                if skydive: wait_tick(job,start)
                else: job['stop'].wait(.05)
            if skydive and not job['stop'].wait(max(0,start+duration+.1-time.monotonic())):
                job['measured_position']=self.rpc(service+'/GetPosition')['position']
        return self.start_job('gripper-'+side,work)

    def head(self, yaw, pitch, speed=math.radians(8)):
        target=np.array([finite(yaw,-1.2,1.2),finite(pitch,-.06,.6215)])
        speed=finite(speed,math.radians(.5),math.radians(15))
        def work(job):
            pose=self.rpc('HeadController/GetPose');initial=np.array([pose['yaw'],pose['pitch']])
            duration=max(.2,float(np.max(np.abs(target-initial)))/speed);start=time.monotonic();completed=False
            try:
                while not job['stop'].is_set():
                    a=min(1,(time.monotonic()-start)/duration);goal=initial+(target-initial)*a
                    self.rpc('HeadController/SetPose',{'yaw':float(goal[0]),'pitch':float(goal[1])},.5)
                    job['progress']=a
                    if a==1:completed=True;break
                    job['stop'].wait(.05)
            finally:
                if not completed and not self.estopped:self.rpc('HeadController/SetPose',self.rpc('HeadController/GetPose'),.5)
        return self.start_job('head',work)

    def enable_drive(self):
        self.rpc('Navigation/SetNavigationMode',{'mode':1})
        self.rpc('ChassisController/SetControlMode',{'mode':2})
        self.drive['enabled']=True
        self.log('velocity_drive_enabled')

    def disable_drive(self):
        with self.lock:
            self.drive['enabled'] = False
            self.stop_drive()
        self.log('velocity_drive_disabled')

    def stop_drive(self):
        with self.lock:
            self.drive.update(x=0.,yaw=0.,until=0.)
            if self.drive['active']:
                self.rpc('ChassisController/SetVelocity',{'vel_x':0.,'vel_y':0.,'vel_yaw':0.},.3)
                self.drive['active'] = False

    def drive_command(self,x,yaw):
        x, yaw = finite(x,-.25,.25), finite(yaw,-.5,.5)
        with self.lock:
            if x==0 and yaw==0:
                self.stop_drive()
                return
            if not self.drive['enabled']: raise RuntimeError('请先启用底盘速度遥控')
            if self.job and self.job['state']=='running':raise RuntimeError('请先等待当前运动任务结束')
            self.drive.update(x=x,yaw=yaw,until=time.monotonic()+.3,active=True)

    def sdk_heartbeat(self):
        # Preparing controllers holds self.lock. Keep the vendor lease alive
        # independently while that preparation is in progress.
        while not self.stop.wait(.25):
            owner=self.owner
            if not owner or self.fault or time.monotonic()-self.last_lease>10:
                continue
            try:
                reply=self.rpc('State/HeartBeat',{'client_id':'quanta-console'},.5)
                if not reply.get('success',False):
                    raise RuntimeError('SDK心跳被拒绝')
            except Exception as error:
                with self.lock:
                    if self.owner!=owner:
                        continue
                    self.fault=str(error)
                    self.drive.update(x=0.,yaw=0.,until=0.,enabled=False)
                    if self.job and self.job['state']=='running':self.job['stop'].set()
                    self.log('watchdog_error',error=str(error))

    def watch(self):
        last_drive=0
        while not self.stop.wait(.025):
            try:
                now=time.monotonic()
                with self.lock:
                    emergency=self.state.get('readings',{}).get('health',{}).get('safety',{}).get('emergency_stop_active',False)
                    job=self.job
                    recovering=job and job.get('kind')=='motor-recovery' and job.get('state')=='running'
                    if recovering and not emergency:job['initial_emergency']=False
                    if emergency:
                        self.estopped=True
                        self.drive.update(x=0.,yaw=0.,until=0.)
                        # The stop that prompted recovery must not cancel that same
                        # recovery. Explicit stop/lease loss still cancels immediately;
                        # once cleared, a new hardware emergency also cancels it.
                        if job and job['state']=='running' and not (recovering and job.get('initial_emergency')):job['stop'].set()
                if self.owner and now-self.last_lease>10:
                    self.release();continue
                with self.lock:
                    now=time.monotonic()
                    if self.drive['active'] and now-last_drive>=.045:
                        last_drive=now
                        if now>=self.drive['until']:
                            self.stop_drive()
                        else:
                            self.rpc('ChassisController/SetVelocity',{'vel_x':self.drive['x'],'vel_y':0.,'vel_yaw':self.drive['yaw']},.2)
            except Exception as e:
                self.log('watchdog_error',error=str(e))
                self.fault=str(e)
                self.drive.update(x=0.,yaw=0.,until=0.,enabled=False)
                if self.job and self.job['state']=='running':self.job['stop'].set()

    def _arm_read_poll_block_reason(self):
        """Observe Linux FLOCK ownership without acquiring an observer lock.

        SDK one-shot subscription cancellation is an identified risk, but the
        exact crash caller is not proven. This patch only contains background
        polling while another program owns the arms; it changes no controls.
        """
        with self.lock:
            own_handle=self.filelock
            if self.owner and own_handle is not None and not own_handle.closed:
                return None
        path=Path.home()/'.dreamlabs/arms.lock'
        try:before=path.stat()
        except FileNotFoundError:return None
        except OSError as error:
            return '无法确认机械臂锁状态；已暂停机械臂只读轮询：'+str(error)
        try:
            identity=(os.major(before.st_dev),os.minor(before.st_dev),before.st_ino)
            records=Path('/proc/locks').read_text().splitlines()
            blocked=False
            for line in records:
                fields=line.split()
                if len(fields)<8 or fields[1]!='FLOCK' or fields[3]!='WRITE':continue
                device=fields[5].split(':')
                if len(device)!=3:raise ValueError('Unrecognized kernel lock identity')
                candidate=(int(device[0],16),int(device[1],16),int(device[2]))
                if candidate==identity:blocked=True;break
            after=path.stat()
            if (after.st_dev,after.st_ino)!=(before.st_dev,before.st_ino):
                return '机械臂锁文件已变化；已暂停机械臂只读轮询'
            if blocked:
                return '其他程序正独占机械臂；已跳过 SDK 关节、末端与夹爪只读轮询'
        except (OSError,ValueError) as error:
            return '无法只读核验内核机械臂锁；已暂停机械臂只读轮询：'+str(error)
        return None

    def _cached_telemetry(self,name):
        with self.telemetry_lock:
            if self.telemetry is None:self.telemetry=Telemetry()
            worker=self.telemetry
        return worker.read(name)

    def _close_telemetry(self):
        with self.telemetry_lock:
            worker=self.telemetry;self.telemetry=None
        if worker is not None:
            try:worker.close()
            except Exception as error:self.log('telemetry_close_error',error=str(error))

    def _poll_schedule(self, now):
        methods={'health':'RobotStatus/GetRobotStatus','system':'System/GetDynamicInfo','mode':'RobotControl/GetManipulatorControlMode',
                 'lift':'LiftController/GetLiftPosition','head':'HeadController/GetPose','odom':'ChassisController/GetOdometry',
                 'chassis_mode':'ChassisController/GetControlMode',
                 'left_joints':'LeftArmController/GetJointStates','right_joints':'RightArmController/GetJointStates',
                 'left_pose':'LeftArmController/GetEndPose','right_pose':'RightArmController/GetEndPose',
                 'left_grip':'LeftGripperController/GetPosition','right_grip':'RightGripperController/GetPosition'}
        with self.lock:
            controlling=bool(self.owner or (self.job and self.job.get('state')=='running'))
            self._view_until={page:until for page,until in self._view_until.items() if until>now}
            pages=set(self._view_until)
        if controlling:
            selected=set(methods);intervals={key:.5 for key in methods}
        elif pages:
            selected={'health'}
            if pages & {'all','overview','sensors','sdk'}:selected.update(('system','mode','lift'))
            if pages & {'all','chassis'}:selected.update(('odom','chassis_mode'))
            if pages & {'all','lift-head'}:selected.update(('lift','head'))
            if pages & {'all','arms'}:selected.update(('mode','left_joints','right_joints','left_pose','right_pose','left_grip','right_grip'))
            if pages & {'modes'}:selected.update(('mode','chassis_mode','system'))
            intervals={key:1. for key in selected}
            intervals.update(system=5.,mode=2.,chassis_mode=2.)
        else:
            return {}
        return {key:method for key,method in methods.items()
                if key in selected and now-self._poll_last.get(key,-float('inf'))>=intervals[key]}

    def poll(self):
        arm_reads={'left_joints','right_joints','left_pose','right_pose','left_grip','right_grip'}
        while not self.stop.is_set():
            self._poll_wakeup.clear()
            started=time.time();now=time.monotonic()
            due=self._poll_schedule(now)
            if due:
                def read(item):
                    name,key=item
                    if name in arm_reads:
                        reason=self._arm_read_poll_block_reason()
                        if reason:return name,None,None,reason
                    try:
                        value=self._cached_telemetry(name) if name in TELEMETRY_TOPICS else self.rpc(key,timeout=.5)
                        return name,value,None,None
                    except Exception as e:return name,None,str(e),None
                results=list(self.pool.map(read,due.items()))
                with self.lock:
                    readings=dict(self.state.get('readings',{}));errors=dict(self.state.get('errors',{}))
                    skipped=dict(self.state.get('skipped_readings',{}));times=dict(self.state.get('reading_times',{}))
                    for name,value,error,skip in results:
                        self._poll_last[name]=now
                        if times.get(name,0)>started:continue
                        errors.pop(name,None);skipped.pop(name,None)
                        if skip or error:
                            readings.pop(name,None);times.pop(name,None)
                            if skip:skipped[name]=skip
                            else:errors[name]=error[:250]
                        else:
                            if name=='health':
                                try:value=json.loads(value.get('json','{}'))
                                except (ValueError,TypeError):pass
                            readings[name]=value;times[name]=started
                    self.state={'connected':bool(readings),'readings':readings,'errors':errors,'sample_time':started,
                                'reading_times':times,'skipped_readings':skipped,'arm_poll_paused':bool(skipped)}
            else:
                with self.lock:
                    idle=not self.owner and not self._view_until and not (self.job and self.job.get('state')=='running')
                if idle:self._close_telemetry()
            self._poll_wakeup.wait(.25)

    def close(self):
        self.stop.set()
        self._poll_wakeup.set()
        if self.owner:self.release()
        for thread in self.threads:thread.join(timeout=3)
        self.pool.shutdown(wait=True,cancel_futures=True)
        self._close_telemetry()
        self.sdk.close()
