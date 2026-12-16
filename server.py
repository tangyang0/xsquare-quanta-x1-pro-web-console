import asyncio
import base64
from contextlib import asynccontextmanager
import json
import math
import secrets
import time
from urllib.parse import urlsplit
from fastapi import FastAPI, Request, HTTPException
from fastapi.responses import FileResponse, StreamingResponse, JSONResponse
from fastapi.staticfiles import StaticFiles
from control import Console, finite
from cameras import CameraFeed
from sdk import ROOT
from controllers import controller_snapshot
from arm_power import hardware_operation, motor_recovery

console=None
feeds={}

@asynccontextmanager
async def lifespan(app):
    global console,feeds
    console=Console()
    for name,key in [('front','HeadCamera/GetRGBVideoStream'),('left','LeftArmCamera/GetVideoStream'),('right','RightArmCamera/GetVideoStream')]:
        if key in console.sdk.methods:feeds[name]=CameraFeed(console.sdk,key)
    yield
    for feed in feeds.values():feed.close()
    console.close()

app=FastAPI(title='QUANTA Control Console',lifespan=lifespan,docs_url='/api/docs',redoc_url=None)
app.mount('/static',StaticFiles(directory=ROOT/'static'),name='static')

@app.middleware('http')
async def same_origin(request,call_next):
    if request.method not in ('GET','HEAD','OPTIONS'):
        if int(request.headers.get('content-length','0')) > 8*1024*1024:
            return JSONResponse({'detail':'请求不能超过8MB'},status_code=413)
        origin=request.headers.get('origin')
        if origin and urlsplit(origin).netloc!=request.headers.get('host'):
            return JSONResponse({'detail':'仅允许同源控制请求'},status_code=403)
        if request.headers.get('content-type','').split(';')[0]!='application/json':
            return JSONResponse({'detail':'请求需要application/json'},status_code=415)
    response=await call_next(request)
    response.headers['X-Content-Type-Options']='nosniff'
    response.headers['Referrer-Policy']='same-origin'
    response.headers['Cache-Control']='no-store'
    response.headers['X-Frame-Options']='DENY'
    return response

@app.exception_handler(ValueError)
async def value_error(request,exc):return JSONResponse({'detail':str(exc)},status_code=400)
@app.exception_handler(PermissionError)
async def permission_error(request,exc):return JSONResponse({'detail':str(exc)},status_code=403)
@app.exception_handler(RuntimeError)
async def runtime_error(request,exc):return JSONResponse({'detail':str(exc)},status_code=409)
@app.exception_handler(Exception)
async def sdk_error(request,exc):
    console.log('request_failed',path=request.url.path,error=str(exc)[:800])
    return JSONResponse({'detail':str(exc)[:800]},status_code=502)

def token(request):return request.headers.get('x-control-token','')
def own(request):
    console.require(token(request))
    with console.lock:
        job = console.job
        if job and job['kind']=='dual-arm-home' and job['state']=='running':
            raise RuntimeError('双臂正在原厂回零，请等待完成或点击停止')

@app.get('/')
def index():return FileResponse(ROOT/'static/index.html')
@app.get('/api/status')
def status(request:Request):return console.status(token(request),request.query_params.get('page','all'))
@app.get('/api/catalog')
def catalog():return console.sdk.catalog()
@app.get('/api/controllers')
def controllers():return controller_snapshot()
@app.get('/api/events')
def events():return list(console.events)
@app.get('/api/cameras')
def cameras():return {name:{'error':f.error,'last_frame':f.age,'frames':f.serial} for name,f in feeds.items()}
@app.get('/api/camera/{name}')
def camera(name:str):
    if name not in feeds:raise HTTPException(404,'此相机流不可用')
    return StreamingResponse(feeds[name].frames(),media_type='multipart/x-mixed-replace; boundary=frame')

@app.post('/api/control/acquire')
def acquire(request:Request,body:dict):
    value=console.claim()
    return {'token':value,'recovery_only':console.recovery_only}
@app.post('/api/control/heartbeat')
def heartbeat(request:Request,body:dict):console.keepalive(token(request));return {'ok':True}
@app.post('/api/control/recheck')
def recheck_control(request:Request,body:dict):
    console.keepalive(token(request))
    # Read-only verification: never calls reset/init or enables motors.
    result=motor_recovery()
    with console.lock:
        if token(request)!=console.owner:raise PermissionError('控制会话已失效')
        if console.job and console.job.get('state')=='running':raise RuntimeError('请先停止当前任务')
        health=console.state.get('readings',{}).get('health',{}).get('safety',{})
        fresh=console.state.get('connected') and 0<=time.time()-console.state.get('sample_time',0)<2
        if not fresh or health.get('emergency_stop_active') is not False:
            raise RuntimeError('原厂急停状态未确认正常，不能解除软件锁定')
        safety=result.get('safety',{})
        if safety.get('state')!=0 or safety.get('error'):
            raise RuntimeError('原厂机器人尚未处于正常工作状态，不能解除软件锁定')
        console.estopped=False
        console.log('software_stop_rechecked',safety=safety)
    return {'ok':True,'motion_sent':False}
@app.post('/api/control/release')
def release(request:Request,body:dict):
    if token(request)!=console.owner:raise PermissionError('不是当前控制者')
    console.release();return {'ok':True}
@app.post('/api/stop')
def stop(request:Request,body:dict):
    # A same-origin observer can always stop motion; acquiring control is unnecessary.
    console.cancel();return {'ok':True}
@app.post('/api/estop')
def estop(request:Request,body:dict):console.cancel(emergency=True);return {'ok':True}
@app.post('/api/recover')
def recover(request:Request,body:dict):
    if token(request)!=console.owner:raise PermissionError('请先接管控制')
    result=console.rpc('RobotControl/RecoverEmergencyStop',timeout=5)
    console.estopped=False;console.log('emergency_recovered');return result
@app.post('/api/drive/enable')
def enable_drive(request:Request,body:dict):own(request);console.enable_drive();return {'ok':True}
@app.post('/api/drive/disable')
def disable_drive(request:Request,body:dict):own(request);console.disable_drive();return {'ok':True}
@app.post('/api/drive')
def drive(request:Request,body:dict):
    with console.lock:
        own(request)
        console.drive_command(body.get('x',0),body.get('yaw',0))
    return {'ok':True}
@app.post('/api/lift')
def lift(request:Request,body:dict):own(request);return console.lift(body['target'],body.get('speed',.05))
def skydive_profile(request, body):
    if body.get('profile') != 'skydive':
        return {}
    if not request.client or request.client.host != '127.0.0.1' or request.url.port != 8089:
        raise PermissionError('Skydive 速度仅适用于 8089 控制台')
    return {'skydive': True}


@app.post('/api/joints')
def joints(request:Request,body:dict):
    own(request);sides=body.get('sides',[body.get('side','right')])
    if not sides or any(s not in ('left','right') for s in sides):raise ValueError('机械臂必须是left或right')
    targets = body['targets']
    if len(sides) == 2 and sides[0] != sides[1] and targets == [[0]*6, [0]*6]:
        console.log('legacy_dual_arm_home_rejected')
        raise RuntimeError('双臂全零目标已改用原厂回零。请刷新网页，再点击“双臂回0（原厂）”。')
    return console.move_joints(sides,targets,body.get('speed',math.radians(5)),**skydive_profile(request,body))
@app.post('/api/pose')
def pose(request:Request,body:dict):
    own(request)
    if body.get('side') not in ('left','right'):raise ValueError('机械臂必须是left或right')
    if body.get('frame')!=body['side']+'_arm_neutral' or body.get('execution')!='single_arm_ik':
        raise RuntimeError('旧版末端接口存在非目标臂运动风险，请刷新页面使用单臂逆解')
    return console.move_pose(body['side'],body['xyz'],body['rpy'],body.get('speed',.025),
                             body.get('angular_speed',math.radians(10)),**skydive_profile(request,body))
@app.post('/api/gripper')
def gripper(request:Request,body:dict):
    own(request)
    if body.get('side') not in ('left','right'):raise ValueError('机械臂必须是left或right')
    return console.gripper(body['side'],body['target'],body.get('speed'),**skydive_profile(request,body))
@app.post('/api/head')
def head(request:Request,body:dict):
    own(request)
    # UI degrees -> native radians; intersect installed X1 SDK and robot URDF limits.
    value={'yaw':finite(math.radians(float(body['yaw'])),-1.2,1.2),
           'pitch':finite(math.radians(float(body['pitch'])),-.06,.6215)}
    return console.head(value['yaw'],value['pitch'],math.radians(float(body.get('speed_deg_s',8))))
@app.post('/api/mode')
def mode(request:Request,body:dict):
    own(request)
    if console.job and console.job['state']=='running':raise RuntimeError('请先停止当前运动任务再切换模式')
    kind=body.get('kind');value=int(body['value'])
    if kind=='manipulator' and value==0:raise RuntimeError('原厂双臂末端模式已隔离，请使用关节模式下的单臂末端控制')
    if kind=='manipulator' and value in (1,2):key='RobotControl/SetManipulatorControlMode';data={'mode':value}
    elif kind=='work' and value in (0,1,2,3):key='System/SetWorkMode';data={'mode':value}
    elif kind=='chassis' and value in (0,1,2):key='ChassisController/SetControlMode';data={'mode':value}
    elif kind=='navigation' and value in (0,1):key='Navigation/SetNavigationMode';data={'mode':value}
    else:raise ValueError('模式参数无效')
    if kind in ('chassis','navigation') and console.drive['enabled']:
        console.disable_drive()
    result=console.set_manipulator_mode(value) if kind=='manipulator' else console.rpc(key,data,5)
    console.log('mode_changed',mode_kind=kind,value=value)
    if kind=='chassis':console.drive['enabled']=False
    return result
@app.get('/api/arms/power')
def arm_power_status():return hardware_operation()

@app.post('/api/arms/power')
def arm_power(request:Request,body:dict):
    own(request)
    side=body.get('side');enabled=body.get('enabled')
    if side not in ('left','right') or type(enabled) is not bool:raise ValueError('机械臂或使能参数无效')
    if body.get('confirmed') is not True:raise ValueError('请先确认机械臂周围空间，失能前托住机械臂')
    if enabled:raise ValueError('组件激活不等于电机使能，请使用“原厂整机恢复使能”；它涉及双臂和升降柱')
    # Reserve the job slot so no motion starts during a hardware transition.
    def work(job):
        if job['stop'].is_set():return
        feedback=console.native_feedback().read('/'+side+'_arm/joint_states',wait=5)
        velocities=feedback.get('velocities',[])
        if len(velocities)!=6 or any(not math.isfinite(v) or abs(v)>.05 for v in velocities):
            raise RuntimeError('请先让机械臂停稳，再切换使能状态')
        if job['stop'].is_set():return
        result=hardware_operation(side,enabled)
        job['result']=result;job['progress']=1
        console.log('arm_power_changed',side=side,enabled=enabled)
    return console.start_job('arm-power',work)

@app.post('/api/grippers/power')
def gripper_power(request:Request,body:dict):
    own(request)
    side=body.get('side');enabled=body.get('enabled')
    if side not in ('left','right') or type(enabled) is not bool:raise ValueError('夹爪或使能参数无效')
    if body.get('confirmed') is not True:raise ValueError('请先确认夹爪空间，失能前取下夹持物')
    def work(job):
        if job['stop'].is_set():return
        feedback=console.native_feedback().read('/'+side+'_gripper/joint_states',wait=5)
        velocities=feedback.get('velocities',[])
        if len(velocities)!=1 or any(not math.isfinite(v) or abs(v)>.05 for v in velocities):
            raise RuntimeError('请先让夹爪停稳，再切换使能状态')
        if job['stop'].is_set():return
        result=hardware_operation(side,enabled,part='gripper')
        job['result']=result;job['progress']=1
        console.log('gripper_power_changed',side=side,enabled=enabled)
    return console.start_job('gripper-power',work)

@app.get('/api/motors/status')
def motor_status():return motor_recovery()

@app.post('/api/motors/recover')
def recover_motors(request:Request,body:dict):
    owner = token(request)
    console.require(owner,allow_estop=True)
    if body.get('confirmed_scope')!='whole_robot':raise ValueError('请确认恢复范围包含双臂和升降柱，初始化期间可能发生移动')
    def work(job):
        with console.lock:
            console.estopped = True
            console.recovery_only = True
        if job['stop'].is_set():return
        initial=motor_recovery()
        safety=initial.get('safety',{})
        hardware_ready=safety.get('state')==0 and not safety.get('error')
        for side in ('left','right'):
            feedback=console.native_feedback().read('/'+side+'_arm/joint_states',wait=5)
            velocities=feedback.get('velocities',[])
            if len(velocities)!=6 or any(not math.isfinite(v) or abs(v)>.05 for v in velocities):
                raise RuntimeError('请先让双臂停稳，再恢复整机使能')
        # Restore software components first; true motor recovery remains vendor-managed.
        for side in ('left','right'):
            if job['stop'].is_set():return
            if not hardware_ready:hardware_operation(side,True)
        if job['stop'].is_set():return
        try:
            # Do not reset/init a safety controller already restored to working.
            result={'recovered':True,'safety':safety} if hardware_ready else motor_recovery(recover=True,stop=job['stop'])
            if job['stop'].is_set():return
            health=console.rpc('RobotStatus/GetRobotStatus')
            if 'json' in health:health=json.loads(health['json'])
            if health.get('safety',{}).get('emergency_stop_active') is True:
                job['phase']='application_recovery'
                result=motor_recovery(application=True,stop=job['stop'])
        except Exception:
            # reset/init may already have reached the controller before failing.
            console.cancel(emergency=True)
            raise
        finally:
            # A cancelled reset/init must never leave a late enable active.
            if job['stop'].is_set():console.cancel(emergency=True)
        if job['stop'].is_set():return
        if result.get('recovered') is not True or result.get('safety',{}).get('state')!=0 or result.get('safety',{}).get('error'):
            raise RuntimeError('原厂整机恢复未确认正常工作状态，保留急停锁定')
        deadline=time.monotonic()+3
        while True:
            if job['stop'].is_set():return
            sampled_at = time.time()
            health=console.rpc('RobotStatus/GetRobotStatus')
            if 'json' in health:health=json.loads(health['json'])
            if health.get('safety',{}).get('emergency_stop_active') is False:break
            if time.monotonic()>deadline:raise RuntimeError('原厂已返回工作状态，但SDK尚未确认解除急停，保留锁定，请稍后核实状态')
            if job['stop'].wait(.1):return
        def check_session():
            with console.lock:
                if (job['stop'].is_set() or console.owner != owner or console.fault
                        or time.monotonic()-console.last_lease > 10):
                    raise RuntimeError('恢复已中止或控制会话已失效')

        with console.lock:
            if job['stop'].is_set():return
            console.state.setdefault('readings',{})['health']=health
            console.state.setdefault('reading_times',{})['health']=sampled_at
            job['initial_emergency'] = False
            job['result']=result
        console.log('vendor_motor_recovered',scope='whole_robot')
        job.update(phase='restoring_motion_control', progress=.8)
        try:
            health, sampled_at = console.prepare_motion_control(check_session)
            with console.lock:
                check_session()
                latest_at = console.state.get('reading_times',{}).get('health',0)
                latest = console.state.get('readings',{}).get('health',{})
                if latest_at > sampled_at and latest.get('safety',{}).get('emergency_stop_active') is not False:
                    raise RuntimeError('收到新的急停状态，保持锁定')
                console.state.setdefault('readings',{})['health'] = health
                console.state.setdefault('reading_times',{})['health'] = sampled_at
                console.recovery_only = False
                console.estopped = False
                job['progress'] = 1
        except Exception as exc:
            if job['stop'].is_set():
                console.cancel(emergency=True)
                return
            raise RuntimeError('原厂已恢复，但网页控制器尚未就绪：'+str(exc)) from exc
    with console.lock:
        console.require(owner,allow_estop=True)
        return console.start_job('motor-recovery',work,allow_estop=True)

@app.post('/api/arms/home')
def dual_arm_home(request:Request,body:dict):
    with console.lock:
        own(request)
        if body.get('confirmed') is not True:
            raise ValueError('请先确认双臂回零的活动空间')
        return console.home_dual_arms()

@app.post('/api/factory-home')
def factory_home(request:Request,body:dict):
    own(request)
    def work(job):console.rpc('RobotControl/Homing',timeout=60);job['progress']=1
    return console.start_job('factory-home',work)

@app.post('/api/rpc')
def rpc(request:Request,body:dict):
    key=body.get('key','');data=body.get('data',{})
    if key not in console.sdk.methods:raise HTTPException(404,'此SDK未提供接口')
    if not isinstance(data,dict):raise ValueError('请求内容必须是JSON对象')
    readonly=console.sdk.readonly(key)
    if not readonly:
        own(request)
        # These routes must use the bounded motion executors, including advanced callers.
        method=key.split('/')[1]
        if method in ('SetJointPositions','SetEndPose','SetLiftPosition','SetVelocity','SetPosition','SetPose','Homing','Reset','SetWorkMode','SetManipulatorControlMode'):
            raise ValueError('请使用对应的控制面板；此接口不允许绕过限速与停止逻辑')
        if key=='State/HeartBeat':raise ValueError('SDK心跳由控制台自动管理')
    desc=console.sdk.methods[key]
    if desc.server_streaming:
        if not readonly:raise ValueError('此流接口不能作为只读采样调用')
        stream=console.sdk.stream(key,data,timeout=3)
        try:result=console.sdk.dict(next(stream))
        finally:stream.cancel()
    else:result=console.rpc(key,data,timeout=5)
    console.log('sdk_read' if readonly else 'sdk_write',method=key)
    return result
